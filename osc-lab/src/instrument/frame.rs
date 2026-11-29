//! Byte-level parsers: the telemetry-region snapshot (bus read) and the
//! TEL burst stream (`Stream`-result status frames on the main bus). Both
//! mirror the firmware's table layout through [`super::regs`]: a TEL row is
//! table bytes at their own addresses ([`tel::Chunks`]).

use osc_protocol::tel::{self, Chunks};
use osc_servo_core::regions::telemetry::tick_flag;

use super::regs::{Reg, telemetry};

/// One decoded read of the telemetry region, the fields a capture judges
/// by. `base` is the read's start address; the slice must cover every field
/// below or parse returns None.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct TelemetrySnapshot {
    pub fault_flags: u8,
    pub fault_code: u8,
    pub pos: u16,
    pub vbus_counts: u16,
    pub limit_flags: u8,
    pub window_floor_q15: u16,
}

fn get<const N: usize>(base: u16, bytes: &[u8], r: Reg) -> Option<[u8; N]> {
    debug_assert_eq!(r.width as usize, N);
    let off = r.addr.checked_sub(base)? as usize;
    bytes.get(off..off + N)?.try_into().ok()
}

impl TelemetrySnapshot {
    pub fn parse(base: u16, bytes: &[u8]) -> Option<Self> {
        use telemetry as t;
        Some(Self {
            fault_flags: u8::from_le_bytes(get(base, bytes, t::FAULT_FLAGS)?),
            fault_code: u8::from_le_bytes(get(base, bytes, t::FAULT_CODE)?),
            pos: u16::from_le_bytes(get(base, bytes, t::POS)?),
            vbus_counts: u16::from_le_bytes(get(base, bytes, t::VBUS_COUNTS)?),
            limit_flags: u8::from_le_bytes(get(base, bytes, t::LIMIT_FLAGS)?),
            window_floor_q15: u16::from_le_bytes(get(base, bytes, t::WINDOW_FLOOR_Q15)?),
        })
    }
}

// The TEL stream.
// One Stream-result status payload (protocol sec 5.6), split by
// `osc_protocol::tel::StreamFrame`: a head (stream_seq, flags, the first
// row's sample_tick), then the rows, each the chunks' table bytes back to
// back (the count from LEN). stream_seq restarts at 0 per arm.

/// The chunk covering `first..=last`, table order.
pub const fn span(first: Reg, last: Reg) -> tel::Chunk {
    tel::Chunk::new(first.addr, last.addr + last.width as u16 - first.addr)
}

/// The raw capture, `--tel-chunks`' default: pos, then current_raw,
/// vmotor_a, vmotor_b, duty and current_trough.
pub const TEL_RAW: Chunks = Chunks::two(
    span(telemetry::POS, telemetry::POS),
    span(telemetry::CURRENT_RAW, telemetry::CURRENT_TROUGH),
);

/// The rows `--tel-chunks` takes by name.
pub const NAMED_ROWS: [(&str, Chunks); 1] = [("raw", TEL_RAW)];

/// The row the servo copies for `chunks` out of a core table `set` writes:
/// core's own layout, not this crate's mirror of it.
#[cfg(test)]
pub fn table_row(
    chunks: Chunks,
    set: impl FnOnce(&mut osc_servo_core::regions::ControlTable),
) -> Vec<u8> {
    use osc_servo_core::{ControlTableCell, RegionStorage, RegionStorageRaw};
    let table = ControlTableCell::new();
    table.with_mut(set);
    let base = table.region_ptr().cast::<u8>();
    let mut out = Vec::new();
    for c in chunks.0 {
        for a in c.addr..c.addr + c.len {
            // SAFETY: a read of the local table; every chunk a test copies
            // is valid, so inside it.
            out.push(unsafe { base.add(a as usize).read() });
        }
    }
    out
}

/// A row's chunks as `addr+len` joined by `,`: `0x5e+2,0x6a+8`.
pub fn chunks_text(chunks: &Chunks) -> String {
    let parts: Vec<String> = chunks
        .0
        .iter()
        .filter(|c| c.len != 0)
        .map(|c| format!("{:#x}+{}", c.addr, c.len))
        .collect();
    parts.join(",")
}

/// The shunt read the drive window `duty_ticks` drove: the firmware's own
/// test (`window::select`) against CALIB `i_window_min_ticks`.
pub fn window_valid(duty_ticks: i16, i_window_min_ticks: u16) -> bool {
    duty_ticks != 0 && duty_ticks.unsigned_abs() >= i_window_min_ticks
}

/// One decoded TEL sample; fields the row does not carry are None. `tick`
/// is the fast-tick index within one burst, from the frames' stamps with
/// the first frame's row 0 at 0, so time = tick / tick_hz and a lost frame
/// or a row the servo dropped shows as a jump.
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct TelFrame {
    pub tick: u64,
    /// The shunt read this tick's drive window: the row's `tick_flags`
    /// I_VALID, else [`window_valid`] on its duty; false with neither.
    pub window_valid: bool,
    pub pos: Option<u16>,
    /// `i_tick_counts`: the signed held current.
    pub current: Option<i16>,
    pub current_trough: Option<u16>,
    /// Signed PWM compare counts the bridge applied, logical direction;
    /// full scale is the servo's `pwm_period_ticks`.
    pub duty_counts: Option<i16>,
    /// `vdiff_counts`.
    pub vdiff: Option<i16>,
    /// `vbus_counts`.
    pub vbus: Option<u16>,
    pub current_raw: Option<u16>,
    pub vmotor_a: Option<u16>,
    pub vmotor_b: Option<u16>,
    pub vbus_raw: Option<u16>,
    pub ntc_raw: Option<u16>,
    /// The chip's 1.2 V reference against VDD (`vref_raw`), the boot
    /// reading: a row carries it only from a chunk over REFS.
    pub vref_raw: Option<u16>,
    /// The medium-rate fields a row carries as last published: the
    /// observer's position (cQ16) and speed (csQ16), the velocity loop's
    /// reference (csQ16, protocol sec 5.6) and which estimate the speed is.
    pub theta_hat_q16: Option<i32>,
    pub omega_hat_q16: Option<i32>,
    pub bench_omega_ref_q16: Option<i32>,
    pub omega_hat_src: Option<u8>,
    /// The row's table bytes as streamed, what a column decoded off the
    /// servo's descriptor reads.
    pub row: RowBytes,
}

/// One row's bytes, at most a row's worth ([`tel::ROW_BYTES_MAX`]).
#[derive(Copy, Clone, Debug, Default, PartialEq, Eq)]
pub struct RowBytes {
    len: u8,
    bytes: [u8; tel::ROW_BYTES_MAX],
}

impl RowBytes {
    pub fn new(row: &[u8]) -> Self {
        let mut r = Self::default();
        let n = row.len().min(tel::ROW_BYTES_MAX);
        r.bytes[..n].copy_from_slice(&row[..n]);
        r.len = n as u8;
        r
    }

    pub fn as_slice(&self) -> &[u8] {
        &self.bytes[..self.len as usize]
    }
}

/// One row of `chunks` at fast tick `tick`; `i_window_min_ticks` is the
/// servo's CALIB floor [`window_valid`] judges a row without `tick_flags`
/// by. A row shorter than the chunks reads as fields absent.
pub fn decode_row(chunks: &Chunks, i_window_min_ticks: u16, row: &[u8], tick: u64) -> TelFrame {
    use telemetry as t;
    let take = |r: Reg| {
        let at = chunks.offset(r.addr, r.width as u16)?;
        let b = row.get(at..at + 2)?;
        Some(u16::from_le_bytes([b[0], b[1]]))
    };
    let word = |r: Reg| {
        let at = chunks.offset(r.addr, r.width as u16)?;
        let b = row.get(at..at + 4)?;
        Some(i32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    };
    let byte = |r: Reg| row.get(chunks.offset(r.addr, r.width as u16)?).copied();
    let duty_counts = take(t::DUTY_TICKS).map(|v| v as i16);
    let valid = match (take(t::TICK_FLAGS), duty_counts) {
        (Some(flags), _) => flags & tick_flag::I_VALID != 0,
        (None, Some(d)) => window_valid(d, i_window_min_ticks),
        (None, None) => false,
    };
    TelFrame {
        tick,
        window_valid: valid,
        pos: take(t::POS),
        current: take(t::I_TICK_COUNTS).map(|v| v as i16),
        current_trough: take(t::CURRENT_TROUGH),
        duty_counts,
        vdiff: take(t::VDIFF_COUNTS).map(|v| v as i16),
        vbus: take(t::VBUS_COUNTS),
        current_raw: take(t::CURRENT_RAW),
        vmotor_a: take(t::VMOTOR_A),
        vmotor_b: take(t::VMOTOR_B),
        vbus_raw: take(t::VBUS_RAW),
        ntc_raw: take(t::NTC_RAW),
        vref_raw: take(t::VREF_RAW),
        theta_hat_q16: word(t::THETA_HAT_Q16),
        omega_hat_q16: word(t::OMEGA_HAT_Q16),
        bench_omega_ref_q16: word(t::BENCH_OMEGA_REF_Q16),
        omega_hat_src: byte(t::OMEGA_HAT_SRC),
        row: RowBytes::new(row),
    }
}

/// Assembles one burst's Stream statuses, in arrival order, into ticked
/// frames. Each frame's rows tick on from its stamp, unwrapped against the
/// previous frame's (a u16 wraps every 3.3 s at 20 kHz, far past any gap
/// inside a burst), so a lost frame or dropped rows leave a tick hole
/// rather than a time skew. The u8 stream_seq counts lost frames.
/// Bursts restart stream_seq at 0, so one assembler serves one burst.
pub struct StreamAssembler {
    chunks: Chunks,
    i_window_min_ticks: u16,
    last_seq: Option<u8>,
    frame_idx: u64,
    /// The previous frame's stamp and the tick it unwrapped to.
    stamp: Option<(u16, u64)>,
    first: Option<u16>,
    holes: u64,
    skipped: u64,
}

impl StreamAssembler {
    /// None unless the servo could arm `chunks` ([`Chunks::valid`]).
    /// `i_window_min_ticks` is the servo's CALIB floor ([`decode_row`]).
    pub fn new(chunks: Chunks, i_window_min_ticks: u16) -> Option<Self> {
        chunks.valid().then_some(Self {
            chunks,
            i_window_min_ticks,
            last_seq: None,
            frame_idx: 0,
            stamp: None,
            first: None,
            holes: 0,
            skipped: 0,
        })
    }

    /// Consume one status: `stream` is true for a Stream-result frame
    /// (anything else is skipped and counted). Decoded samples append to
    /// `out` with their ticks.
    pub fn push(&mut self, stream: bool, payload: &[u8], out: &mut Vec<TelFrame>) {
        let Some(f) = stream
            .then(|| tel::StreamFrame::parse(self.chunks.row_bytes(), payload))
            .flatten()
        else {
            self.skipped += 1;
            return;
        };
        let (idx, expected) = match self.last_seq {
            // bursts arm at seq 0: a nonzero first seq means missed frames
            None => (f.seq as u64, 0),
            Some(last) => (
                self.frame_idx + f.seq.wrapping_sub(last) as u64,
                self.frame_idx + 1,
            ),
        };
        self.holes += idx.saturating_sub(expected);
        self.last_seq = Some(f.seq);
        self.frame_idx = idx;
        let tick = self
            .stamp
            .map_or(0, |(s, t)| t + f.tick.wrapping_sub(s) as u64);
        self.stamp = Some((f.tick, tick));
        self.first.get_or_insert(f.tick);
        out.extend(f.rows().enumerate().map(|(i, row)| {
            decode_row(&self.chunks, self.i_window_min_ticks, row, tick + i as u64)
        }));
    }

    /// The servo's `sample_tick` of the first row received, low 16 bits:
    /// where the burst sits on the servo's own clock.
    pub fn first_stamp(&self) -> Option<u16> {
        self.first
    }

    /// Frames missing from stream_seq continuity (dropped or corrupt).
    pub fn holes(&self) -> u64 {
        self.holes
    }

    /// Statuses that were not decodable stream frames.
    pub fn skipped(&self) -> u64 {
        self.skipped
    }
}

#[cfg(test)]
mod tests {
    use super::telemetry as t;
    use super::*;

    use osc_protocol::tel::{Chunk, encode_stream_head};
    use osc_protocol::wire::STREAM_FLAG_LAST;
    use osc_servo_core::tel::{STREAM_HDR, STREAM_PAYLOAD_MAX};
    use osc_servo_core::{ControlTableCell, RegionStorage, RegionStorageRaw, TelemetryTick};

    /// Every field distinct and in range, duty negative on odd rows, the
    /// shunt window read on even rows.
    fn sample(i: u16) -> (TelemetryTick, u16) {
        let tick = TelemetryTick {
            i_tick_counts: -(i as i16) - 1,
            vdiff_counts: -300 - i as i16,
            duty_ticks: if i.is_multiple_of(2) {
                293
            } else {
                -1200 + i as i16
            },
            pos: 0x100 + i,
            current_trough: 0xB00 + i,
            current_raw: 0x0100 + i,
            vmotor_a: 0x0A00 + i,
            vmotor_b: 0x0B00 + i,
            vbus_raw: 0x0C00 + i,
            ntc_raw: 0x0D00 + i,
            vmotor_a_trough: 0x0700 + i,
            vmotor_b_trough: 0x0800 + i,
            tick_flags: if i.is_multiple_of(2) {
                tick_flag::I_VALID
            } else {
                0
            },
            sample_tick: i as u32,
            _scan: [0x0900 + i; 9],
        };
        (tick, 1800 + i)
    }

    /// The boot reference reading the sample table holds.
    const VREF: u16 = 0x0500;

    /// The row the servo copies for `chunks` out of a table holding
    /// `sample(i)`.
    fn row(chunks: Chunks, i: u16) -> Vec<u8> {
        let (tick, vbus) = sample(i);
        table_row(chunks, |tb| {
            tb.telemetry.tick = tick;
            tb.telemetry.estimates.vbus_counts = vbus;
            tb.telemetry.refs.vref_raw = VREF;
        })
    }

    /// One frame of `count` rows of `sample`, the first stamped `tick`.
    fn payload(chunks: Chunks, seq: u8, last: bool, tick: u16, count: u16) -> Vec<u8> {
        let mut p = vec![0; STREAM_HDR];
        encode_stream_head(seq, last, tick, &mut p);
        for i in 0..count {
            p.extend(row(chunks, i));
        }
        assert!(p.len() <= STREAM_PAYLOAD_MAX);
        p
    }

    /// `sample(i)` as a row of `chunks` should decode, the shunt window
    /// judged on duty alone when the row has no `tick_flags`.
    fn want(chunks: Chunks, floor: u16, tick: u64, i: u16) -> TelFrame {
        let (s, vbus) = sample(i);
        let sel = |r: Reg| chunks.offset(r.addr, r.width as u16).is_some();
        let duty = sel(t::DUTY_TICKS).then_some(s.duty_ticks);
        TelFrame {
            tick,
            window_valid: if sel(t::TICK_FLAGS) {
                s.tick_flags & tick_flag::I_VALID != 0
            } else {
                duty.is_some_and(|d| window_valid(d, floor))
            },
            pos: sel(t::POS).then_some(s.pos),
            current: sel(t::I_TICK_COUNTS).then_some(s.i_tick_counts),
            current_trough: sel(t::CURRENT_TROUGH).then_some(s.current_trough),
            duty_counts: duty,
            vdiff: sel(t::VDIFF_COUNTS).then_some(s.vdiff_counts),
            vbus: sel(t::VBUS_COUNTS).then_some(vbus),
            current_raw: sel(t::CURRENT_RAW).then_some(s.current_raw),
            vmotor_a: sel(t::VMOTOR_A).then_some(s.vmotor_a),
            vmotor_b: sel(t::VMOTOR_B).then_some(s.vmotor_b),
            vbus_raw: sel(t::VBUS_RAW).then_some(s.vbus_raw),
            ntc_raw: sel(t::NTC_RAW).then_some(s.ntc_raw),
            vref_raw: sel(t::VREF_RAW).then_some(VREF),
            row: RowBytes::new(&row(chunks, i)),
            ..TelFrame::default()
        }
    }

    fn decode(chunks: Chunks, floor: u16, p: &[u8]) -> Vec<TelFrame> {
        let mut a = StreamAssembler::new(chunks, floor).expect("valid chunks");
        let mut out = Vec::new();
        a.push(true, p, &mut out);
        assert_eq!((a.holes(), a.skipped()), (0, 0));
        out
    }

    /// The rows the notebooks stream: the raw six, the static-load row and
    /// the rest row.
    const ROWS: [Chunks; 3] = [TEL_RAW, Chunks::one(0x060, 12), Chunks::one(0x05e, 12)];

    #[test]
    fn the_raw_row_is_the_six_raw_fields() {
        assert!(TEL_RAW.valid());
        assert_eq!(
            (TEL_RAW, TEL_RAW.row_bytes()),
            (Chunks::two(Chunk::new(0x05e, 2), Chunk::new(0x064, 10)), 12)
        );
        assert_eq!(chunks_text(&TEL_RAW), "0x5e+2,0x64+10");
    }

    /// The rows, the rail estimate and the boot reference in a second chunk
    /// decode, field for field, the bytes core's table holds at the chunks'
    /// addresses.
    #[test]
    fn every_row_round_trips_the_core_table() {
        let with_vbus = Chunks::two(Chunk::new(0x06a, 8), span(t::VBUS_COUNTS, t::VBUS_COUNTS));
        let flags = Chunks::two(Chunk::new(0x05e, 4), span(t::TICK_FLAGS, t::TICK_FLAGS));
        let with_vref = Chunks::two(Chunk::new(0x05e, 4), span(t::VREF_RAW, t::VREF_RAW));
        for chunks in ROWS.into_iter().chain([with_vbus, flags, with_vref]) {
            for floor in [0, 300] {
                let frames = decode(chunks, floor, &payload(chunks, 0, false, 48, 16));
                assert_eq!(frames.len(), 16);
                for (i, f) in frames.iter().enumerate() {
                    assert_eq!(
                        *f,
                        want(chunks, floor, i as u64, i as u16),
                        "{chunks:?} row {i}"
                    );
                }
            }
        }
    }

    /// The window is the firmware's: a nonzero drive at or over the floor,
    /// either way; `tick_flags`, when the row has them, say it outright.
    #[test]
    fn window_valid_is_the_drive_against_the_floor() {
        assert!(window_valid(160, 160));
        assert!(window_valid(-160, 160));
        assert!(!window_valid(159, 160));
        assert!(!window_valid(-159, 160));
        assert!(!window_valid(0, 0));
        assert!(window_valid(1, 0));
        let flags = Chunks::two(Chunk::new(0x06a, 2), span(t::TICK_FLAGS, t::TICK_FLAGS));
        let p = payload(flags, 0, true, 0, 1);
        assert!(decode(flags, 300, &p)[0].window_valid);
        let p = payload(TEL_RAW, 0, true, 0, 1);
        assert!(decode(TEL_RAW, 160, &p)[0].window_valid);
        assert!(!decode(TEL_RAW, 300, &p)[0].window_valid);
        let pos = Chunks::one(0x05e, 2);
        let p = payload(pos, 0, true, 0, 1);
        assert!(!decode(pos, 0, &p)[0].window_valid, "no duty, no flags");
    }

    /// The margin row and the source check's row decode the medium-rate
    /// fields at their table bytes: the observer's position and speed, the
    /// velocity loop's reference and the speed's source.
    #[test]
    fn the_estimate_fields_decode_from_the_core_table() {
        let table = ControlTableCell::new();
        table.with_mut(|tb| {
            tb.telemetry.estimates.theta_hat_q16 = -(1234 << 16) - 5;
            tb.telemetry.estimates.omega_hat_q16 = 742 << 16;
            tb.telemetry.inject.bench_omega_ref_q16 = -(757 << 16);
            tb.telemetry.estimates.omega_hat_src = 1;
        });
        let base = table.region_ptr().cast::<u8>();
        let copy = |chunks: Chunks| -> Vec<u8> {
            let mut out = Vec::new();
            for c in chunks.0 {
                for a in c.addr..c.addr + c.len {
                    // SAFETY: a read of the local table inside a valid chunk.
                    out.push(unsafe { base.add(a as usize).read() });
                }
            }
            out
        };
        let margin = Chunks::two(
            Chunk::new(t::THETA_HAT_Q16.addr, 8),
            Chunk::new(t::BENCH_OMEGA_REF_Q16.addr, 4),
        );
        let f = decode_row(&margin, 0, &copy(margin), 7);
        assert_eq!(
            (
                f.theta_hat_q16,
                f.omega_hat_q16,
                f.bench_omega_ref_q16,
                f.omega_hat_src
            ),
            (
                Some(-(1234 << 16) - 5),
                Some(742 << 16),
                Some(-(757 << 16)),
                None
            )
        );
        assert_eq!((f.pos, f.current), (None, None));
        let source = Chunks::two(
            Chunk::new(t::OMEGA_HAT_SRC.addr & !1, 2),
            Chunk::new(t::THETA_HAT_Q16.addr, 8),
        );
        let f = decode_row(&source, 0, &copy(source), 7);
        assert_eq!(
            (f.omega_hat_src, f.omega_hat_q16, f.bench_omega_ref_q16),
            (Some(1), Some(742 << 16), None)
        );
    }

    #[test]
    fn stream_golden_six_raw_fields() {
        // the default six at row 0 of sample: pos 0x100, then raw 0x100, va
        // 0xA00, vb 0xB00, duty 293 and trough 0xB00
        let p = [
            0x00, 0x00, 0x30, 0x12, 0x00, 0x01, 0x00, 0x01, 0x00, 0x0A, 0x00, 0x0B, 0x25, 0x01,
            0x00, 0x0B,
        ];
        assert_eq!(p[4..], row(TEL_RAW, 0)[..]);
        let f = decode(TEL_RAW, 160, &p)[0];
        assert!(f.window_valid);
        assert_eq!(f.pos, Some(0x100));
        assert_eq!(f.current_trough, Some(0xB00));
        assert_eq!(f.duty_counts, Some(293));
        assert_eq!(f.current_raw, Some(0x100));
        assert_eq!((f.vmotor_a, f.vmotor_b), (Some(0xA00), Some(0xB00)));
        assert_eq!((f.current, f.vdiff, f.vbus), (None, None, None));
    }

    /// A payload that cannot be a frame of the chunks' rows is skipped,
    /// never decoded: no head, no row, a ragged remainder.
    #[test]
    fn assembler_skips_malformed_payloads() {
        let mut a = StreamAssembler::new(TEL_RAW, 0).unwrap();
        let mut out = Vec::new();
        a.push(true, &[0, 0, 0], &mut out);
        a.push(true, &[0, 0, 0, 0], &mut out);
        let mut p = payload(TEL_RAW, 0, false, 0, 2);
        p.pop();
        a.push(true, &p, &mut out);
        assert!(out.is_empty());
        assert_eq!(a.skipped(), 3);
    }

    /// A host takes the row count from LEN, never 16: a 24-row frame and a
    /// 5-row frame run on tick for tick.
    #[test]
    fn assembler_takes_any_row_count_from_the_length() {
        let frame = |seq: u8, last: bool, tick: u16, rows: u16| {
            let mut p = vec![seq, if last { STREAM_FLAG_LAST } else { 0 }];
            p.extend(tick.to_le_bytes());
            for i in 0..rows {
                p.extend((tick + i).to_le_bytes());
            }
            p
        };
        let mut a = StreamAssembler::new(Chunks::one(0x05e, 2), 0).unwrap();
        let mut out = Vec::new();
        a.push(true, &frame(0, false, 100, 24), &mut out);
        a.push(true, &frame(1, true, 124, 5), &mut out);
        assert_eq!(out.len(), 29);
        for (k, f) in out.iter().enumerate() {
            assert_eq!((f.tick, f.pos), (k as u64, Some(100 + k as u16)));
        }
        assert_eq!((a.holes(), a.skipped()), (0, 0));
    }

    #[test]
    fn assembler_ticks_run_through_the_seq_and_stamp_wraps() {
        // 258 one-row frames 16 ticks apart: seq wraps 255 -> 0 with no
        // hole, the stamp wraps past 0xFFFF on the way
        let pos = Chunks::one(0x05e, 2);
        let mut a = StreamAssembler::new(pos, 0).unwrap();
        let mut out = Vec::new();
        for k in 0..258u64 {
            let tick = 0xF000u16.wrapping_add(16 * k as u16);
            a.push(true, &payload(pos, k as u8, k == 257, tick, 1), &mut out);
        }
        assert_eq!(out.len(), 258);
        assert_eq!(out[0].tick, 0);
        assert_eq!(out[255].tick, 255 * 16);
        assert_eq!(out[257].tick, 257 * 16);
        assert_eq!((a.holes(), a.skipped()), (0, 0));
    }

    #[test]
    fn assembler_missing_frame_leaves_a_seq_hole_and_a_tick_jump() {
        let pos = Chunks::one(0x05e, 2);
        let mut a = StreamAssembler::new(pos, 0).unwrap();
        let mut out = Vec::new();
        for seq in [0u8, 1, 3] {
            a.push(
                true,
                &payload(pos, seq, seq == 3, 16 * seq as u16, 16),
                &mut out,
            );
        }
        assert_eq!(out.len(), 48);
        assert_eq!(out[31].tick, 31);
        assert_eq!(out[32].tick, 48, "frame 2 dropped: ticks jump 32 -> 48");
        assert_eq!(a.holes(), 1);
    }

    /// Rows the servo dropped against full buffers leave seq whole: only
    /// the stamp tells.
    #[test]
    fn assembler_dropped_rows_jump_the_ticks_not_the_seq() {
        let pos = Chunks::one(0x05e, 2);
        let mut a = StreamAssembler::new(pos, 0).unwrap();
        let mut out = Vec::new();
        a.push(true, &payload(pos, 0, false, 7, 16), &mut out);
        a.push(true, &payload(pos, 1, true, 7 + 20, 16), &mut out);
        assert_eq!(out.len(), 32);
        assert_eq!((out[15].tick, out[16].tick), (15, 20));
        assert_eq!(a.holes(), 0);
    }

    #[test]
    fn assembler_skips_non_stream_statuses() {
        let pos = Chunks::one(0x05e, 2);
        let mut a = StreamAssembler::new(pos, 0).unwrap();
        let mut out = Vec::new();
        a.push(false, &[0x55, 0xAA], &mut out); // an OK ack, not a frame
        a.push(true, &payload(pos, 0, true, 0, 2), &mut out);
        assert_eq!(out.len(), 2);
        assert_eq!((a.skipped(), a.holes()), (1, 0));
    }

    #[test]
    fn assembler_refuses_chunks_the_servo_would_not_arm() {
        assert!(StreamAssembler::new(Chunks::NONE, 0).is_none());
        assert!(StreamAssembler::new(Chunks::one(0x04d, 2), 0).is_none());
        assert!(StreamAssembler::new(Chunks::one(0x04c, 14), 0).is_none());
        for c in ROWS {
            assert!(StreamAssembler::new(c, 0).is_some());
        }
    }

    #[test]
    fn telemetry_snapshot_parses_a_synthetic_region() {
        let base = 0x0010u16;
        let mut bytes = vec![0u8; 192];
        let put = |b: &mut [u8], r: Reg, v: &[u8]| {
            let off = (r.addr - base) as usize;
            b[off..off + v.len()].copy_from_slice(v);
        };
        put(&mut bytes, t::FAULT_FLAGS, &[0x20]);
        put(&mut bytes, t::FAULT_CODE, &[6]);
        put(&mut bytes, t::VBUS_COUNTS, &1713u16.to_le_bytes());
        put(&mut bytes, t::POS, &2421u16.to_le_bytes());
        put(&mut bytes, t::LIMIT_FLAGS, &[0x09]);
        put(&mut bytes, t::WINDOW_FLOOR_Q15, &4356u16.to_le_bytes());
        let s = TelemetrySnapshot::parse(base, &bytes).unwrap();
        assert_eq!(
            s,
            TelemetrySnapshot {
                fault_flags: 0x20,
                fault_code: 6,
                pos: 2421,
                vbus_counts: 1713,
                limit_flags: 0x09,
                window_floor_q15: 4356,
            }
        );
        assert!(
            TelemetrySnapshot::parse(base, &bytes[..0x72]).is_none(),
            "short read"
        );
        assert!(
            TelemetrySnapshot::parse(0x0011, &bytes).is_none(),
            "base past a field"
        );
    }
}
