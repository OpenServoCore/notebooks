//! The wire moves a capture makes: register writes, the telemetry read,
//! one TEL burst on the main bus (HOLD+COMMIT when it carries a goal) with
//! the line's admission checked before the arm, the high-rate burst
//! handshake, and the stall permit lease a drive holds between them.

use std::sync::atomic::{AtomicBool, Ordering};
use std::time::Duration;

use anyhow::{Context, Result, bail};
use osc_client::blocking::Client;
use osc_client::descriptor::Descriptor;
use osc_client::pipe::Pipe;
use osc_client::{BaudRate, Id, Inst, Opcode, Outcome, ResultCode};
use osc_protocol::build;
use osc_protocol::tel::{self, Chunks};
use osc_servo_abi::table::TABLE_BYTES;
use osc_servo_abi::table::identity::CapabilityFlags;
use osc_servo_abi::tel::{BAUD, ROW_BYTES_MAX, RowCheck};

use super::servo::Servo;
use super::snapshot::{read_bool, read_u16};
use crate::instrument::burst::{self, ArmSeen, BurstIo, Capture, CaptureCfg, Pre};
use crate::instrument::frame::{
    NAMED_ROWS, StreamAssembler, TelFrame, TelemetrySnapshot, chunks_text,
};
use crate::instrument::limits::{DEADMAN_TICKS, PermitLease, travel};
use crate::instrument::regs::{Reg, calib, config, control, telemetry};
use crate::instrument::units::{self, SenseParams};

pub(crate) static STOP: AtomicBool = AtomicBool::new(false);

pub(crate) fn install_ctrlc() {
    let _ = ctrlc::set_handler(|| STOP.store(true, Ordering::SeqCst));
}

/// Write one register, value LE-truncated to the field width (negative
/// i32 -> correct two's complement for 2/4-byte fields).
pub(crate) fn write_reg<P: Pipe>(c: &mut Client<P>, id: Id, reg: Reg, value: i32) -> Result<()> {
    let bytes = value.to_le_bytes();
    c.write(id, reg.addr, &bytes[..reg.width as usize])
        .with_context(|| format!("write addr {:#06x}", reg.addr))?;
    Ok(())
}

pub(crate) fn read_i32<P: Pipe>(c: &mut Client<P>, id: Id, reg: Reg) -> Result<i32> {
    let raw = c.read(id, reg.addr, 4).context("field read")?;
    Ok(i32::from_le_bytes([raw[0], raw[1], raw[2], raw[3]]))
}

const TEL_BASE: u16 = telemetry::FAULT_FLAGS.addr;
const TEL_LEN: u16 = telemetry::WINDOW_FLOOR_Q15.addr + 2 - TEL_BASE;

/// One telemetry snapshot.
pub(crate) fn read_snapshot<P: Pipe>(c: &mut Client<P>, id: Id) -> Result<TelemetrySnapshot> {
    let raw = c.read(id, TEL_BASE, TEL_LEN).context("telemetry read")?;
    TelemetrySnapshot::parse(TEL_BASE, &raw).context("telemetry parse (short read?)")
}

/// The stall permit lease on the servo's clock ([`PermitLease`]): writes go
/// out through it so it sees torque and permit, and `keep` rewrites a held
/// permit when a refresh is due. With `hold` set, every torque enable is
/// followed by the permit. On the experiment image (`experiment`,
/// [`Servo::experiment`]) the lease is the bus dead-man instead: every
/// torque enable is preceded by `bus_deadman_ticks`, hold or not, the same
/// write repeats at the permit's cadence, and torque off alone releases it.
/// [`Lease::deadman`] is that dead-man lease on any image, never the permit.
pub(crate) struct Lease {
    state: PermitLease,
    hold: bool,
    /// The count the dead-man is fed with, when the lease is the dead-man.
    deadman: Option<u16>,
}

impl Lease {
    pub(crate) fn new(hold: bool, experiment: bool) -> Self {
        Self {
            state: PermitLease::new(experiment),
            hold,
            deadman: experiment.then_some(DEADMAN_TICKS),
        }
    }

    /// The bus dead-man at `ticks` and no stall permit, whatever the image:
    /// a closed-loop run keeps the firmware's stall protection.
    pub(crate) fn deadman(ticks: u16) -> Self {
        Self {
            state: PermitLease::new(true),
            hold: false,
            deadman: Some(ticks),
        }
    }

    /// The held register's write: the dead-man on the experiment image,
    /// the permit on the production one.
    fn feed<S: Servo>(&mut self, s: &mut S) -> Result<()> {
        let (reg, value) = match self.deadman {
            Some(ticks) => (control::BUS_DEADMAN_TICKS, ticks as i32),
            None => (control::STALL_PERMIT, 1),
        };
        self.write(s, reg, value)
    }

    pub(crate) fn write<S: Servo>(&mut self, s: &mut S, reg: Reg, value: i32) -> Result<()> {
        s.write(reg, value)?;
        self.state.wrote(reg, value, s.now_ms());
        Ok(())
    }

    /// The dead-man, then torque on, on the experiment image: the enable
    /// starts the countdown from the field, and a field changed under
    /// torque can be reloaded from the kernel's stale read of it, 0 after a
    /// boot, which trips at once. Else torque on, then the permit when this
    /// run holds one.
    pub(crate) fn torque_on<S: Servo>(&mut self, s: &mut S) -> Result<()> {
        if self.deadman.is_some() {
            self.feed(s)?;
            return self.write(s, control::TORQUE_ENABLE, 1);
        }
        self.write(s, control::TORQUE_ENABLE, 1)?;
        if self.hold {
            self.feed(s)?;
        }
        Ok(())
    }

    pub(crate) fn keep<S: Servo>(&mut self, s: &mut S) -> Result<()> {
        if self.state.due(s.now_ms()) {
            self.feed(s)?;
        }
        Ok(())
    }

    /// Refuse a TEL burst the held permit would lapse inside.
    pub(crate) fn check_stream(&self, samples: u32) -> Result<()> {
        self.state
            .check_stream(stream_span(samples).as_millis() as u32)?;
        Ok(())
    }
}

/// The sampled span of a TEL burst: one sample per 50 us fast tick.
fn stream_span(samples: u32) -> Duration {
    Duration::from_micros(samples as u64 * 50)
}

/// Whole-burst window: the sampled span plus wire/turnaround margin. The
/// client pipe guard must sit above it (see exchange_stream).
fn stream_window(samples: u16) -> Duration {
    stream_span(samples.into()) * 5 / 4 + Duration::from_millis(250)
}

/// The longest TEL burst the servo arms: its descriptor's `tel_count` max,
/// else the field's whole range, one row per fast tick at `tick_hz`.
#[derive(Copy, Clone, Debug, PartialEq)]
pub(crate) struct BurstCap {
    pub(crate) rows: u16,
    pub(crate) tick_hz: f64,
}

impl BurstCap {
    pub(crate) fn of(d: &Descriptor, tick_hz: f64) -> Result<Self> {
        let f = crate::descriptor::field(d, "tel_count")?;
        let range = u64::MAX >> (64 - 8 * u32::from(f.width.clamp(1, 8)));
        let rows = f
            .max
            .map_or(Some(range), |m| u64::try_from(m).ok())
            .map_or(0, |m| m.min(u16::MAX as u64) as u16);
        if rows == 0 {
            bail!("the descriptor's tel_count max {:?} arms no burst", f.max);
        }
        if tick_hz <= 0.0 {
            bail!("the servo publishes no tick rate, and a burst's rows time by it");
        }
        Ok(Self { rows, tick_hz })
    }

    pub(crate) fn ms(&self) -> f64 {
        self.rows as f64 * 1000.0 / self.tick_hz
    }

    /// `samples` as one burst's rows, refused before anything is sent when
    /// over the cap: the servo answers that arm with Validation.
    pub(crate) fn check(&self, samples: u32) -> Result<u16> {
        match u16::try_from(samples) {
            Ok(n) if n <= self.rows => Ok(n),
            _ => bail!(
                "a TEL burst of {samples} rows ({:.0} ms) is over the {} rows ({:.0} ms) the servo \
                 arms at most (its tel_count max at {:.0} Hz): refused before the arm",
                samples as f64 * 1000.0 / self.tick_hz,
                self.rows,
                self.ms(),
                self.tick_hz
            ),
        }
    }
}

/// Per-burst evidence for the diag line.
#[derive(Default)]
pub(crate) struct BurstStats {
    pub(crate) frames: usize,
    pub(crate) samples: usize,
    pub(crate) holes: u64,
    pub(crate) garble: u16,
    /// Whole adapter RX rings lost unread; their frames are among `holes`.
    pub(crate) laps: u16,
    /// TEL rows the servo dropped from the burst: [`Servo::stream`] reads
    /// them off the table, a bare burst leaves 0.
    pub(crate) rows_dropped: u16,
    /// The first row's `sample_tick`, low 16 bits.
    pub(crate) stamp0: Option<u16>,
    /// When the host was ready to send the stream's carrier and when the
    /// carrier went out, ms on the servo's clock: [`Servo::burst`] sets
    /// both.
    pub(crate) staged_ms: f64,
    pub(crate) sent_ms: f64,
}

/// Chunks a burst can stream, or why not in words: the servo's own arm
/// rules ([`Chunks::valid`]). Whether the row fits the line is the servo's
/// call ([`admit_tel_chunks`]).
pub(crate) fn check_tel_chunks(chunks: Chunks) -> Result<Chunks> {
    if !chunks.valid() {
        bail!(
            "TEL chunks {} are not a row: each chunk starts and ends on an even address \
             below {}, the first one is not empty, and the row is at most {} B",
            chunks_text(&chunks),
            TABLE_BYTES,
            ROW_BYTES_MAX
        );
    }
    Ok(chunks)
}

/// Chunks as a user writes them, a row's name ([`NAMED_ROWS`]) or
/// `addr+len` joined by `,` (`0x5e+2`, `0x5e+2,0x6a+8`; addresses hex or
/// decimal), checked against the arm rules.
pub(crate) fn parse_tel_chunks(text: &str) -> Result<Chunks> {
    if let Some((_, row)) = NAMED_ROWS.iter().find(|(name, _)| *name == text.trim()) {
        return check_tel_chunks(*row);
    }
    let mut chunks = Chunks::NONE;
    for (n, part) in text.split(',').enumerate() {
        let (addr, len) = part
            .trim()
            .split_once('+')
            .with_context(|| format!("TEL chunk {part:?} is not addr+len"))?;
        let c = chunks
            .0
            .get_mut(n)
            .with_context(|| format!("{text:?}: a row has at most {} chunks", tel::CHUNKS_MAX))?;
        *c = tel::Chunk::new(crate::parse_u16(addr)?, crate::parse_u16(len)?);
    }
    check_tel_chunks(chunks)
}

/// The servo's identity block and its bus rate as the rig reads them: the
/// capability word, the line's rate and the longest TEL row a burst arms
/// with (protocol sec 5.4 and 5.6).
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct Identity {
    pub(crate) caps: u32,
    pub(crate) baud: BaudRate,
    pub(crate) row_bytes_max: usize,
}

impl Identity {
    /// The servo runs the experiment image (kernel sec 2.7).
    pub(crate) fn experiment(&self) -> bool {
        self.caps & CapabilityFlags::EXPERIMENT.bits() != 0
    }
}

/// What a burst needs of the servo ahead of its arm, read once a run
/// ([`Servo::tel_line`]): the line's rate and the longest row a burst arms
/// with ([`identity`]), and the floor its rows' windows are judged
/// against, `i_window_min_ticks`. None moves under a drive: the row limit
/// is the image's, the floor is read-only board data, and a servo whose
/// line changed rate answers this client no more.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub(crate) struct TelLine {
    pub(crate) baud: BaudRate,
    pub(crate) row_bytes_max: usize,
    pub(crate) floor: u16,
}

impl TelLine {
    pub(crate) fn read<P: Pipe>(c: &mut Client<P>, id: Id) -> Result<Self> {
        let i = identity(c, id)?;
        Ok(Self {
            baud: i.baud,
            row_bytes_max: i.row_bytes_max,
            floor: read_u16(c, id, calib::I_WINDOW_MIN_TICKS)?,
        })
    }

    /// Chunks the servo streams on this line ([`admit_tel_chunks`]).
    pub(crate) fn admit(&self, chunks: Chunks) -> Result<Chunks> {
        admit_tel_chunks(chunks, self.baud, self.row_bytes_max)
    }
}

pub(crate) fn identity<P: Pipe>(c: &mut Client<P>, id: Id) -> Result<Identity> {
    use osc_servo_abi::table::addr::config::common::BAUD_RATE_IDX;
    use osc_servo_abi::table::addr::identity::common::{
        CAPABILITY_FLAGS, FIRMWARE_VERSION, TEL_ROW_BYTES_MAX,
    };
    let n = TEL_ROW_BYTES_MAX + 1 - FIRMWARE_VERSION;
    let raw = c.read(id, FIRMWARE_VERSION, n).context("identity read")?;
    let at = |addr: u16, width: usize| {
        let off = (addr - FIRMWARE_VERSION) as usize;
        raw.get(off..off + width).context("short identity read")
    };
    let fw = u16::from_le_bytes(at(FIRMWARE_VERSION, 2)?.try_into()?);
    // the bus settings lie where this build's table puts them only on a
    // servo of its layout
    if !osc_client::layout_matches(fw) {
        return Err(osc_client::Error::Layout { fw }.into());
    }
    let caps = u32::from_le_bytes(at(CAPABILITY_FLAGS, 4)?.try_into()?);
    if caps & CapabilityFlags::TEL_ROWS.bits() == 0 {
        bail!("the servo publishes no TEL row limits: its firmware predates packed TEL rows");
    }
    let max = at(TEL_ROW_BYTES_MAX, 1)?[0];
    let idx = *c
        .read(id, BAUD_RATE_IDX, 1)
        .context("baud read")?
        .first()
        .context("short baud read")?;
    let baud = BaudRate::from_idx(idx).with_context(|| format!("baud_rate_idx {idx}"))?;
    Ok(Identity {
        caps,
        baud,
        row_bytes_max: max as usize,
    })
}

/// Chunks the servo streams on a line at `baud` with rows of at most `max`
/// B, or why not in words. The servo acks an arm at any other rate and
/// never streams.
pub(crate) fn admit_tel_chunks(chunks: Chunks, baud: BaudRate, max: usize) -> Result<Chunks> {
    if baud != BAUD {
        bail!(
            "TEL streams at {} Mbaud only and the bus runs at {} kbaud: raise the bus rate to \
             {}M, and use a short cable with good contacts",
            BAUD.as_hz() / 1_000_000,
            baud.as_hz() / 1000,
            BAUD.as_hz() / 1_000_000
        );
    }
    let row = check_tel_chunks(chunks)?.row_bytes();
    if row > max {
        bail!(
            "TEL chunks {} make {row} B rows; the servo streams rows of at most {max} B (its \
             tel_row_bytes_max, protocol sec 5.6)",
            chunks_text(&chunks)
        );
    }
    Ok(chunks)
}

/// The one WRITE that sets the row and arms the burst: the four chunk
/// registers, then `tel_count`.
fn tel_arm(chunks: &Chunks, samples: u16) -> [u8; 4 * tel::CHUNKS_MAX + 2] {
    let mut arm = [0; 4 * tel::CHUNKS_MAX + 2];
    let (regs, count) = arm.split_at_mut(4 * tel::CHUNKS_MAX);
    regs.copy_from_slice(&chunks.to_le_bytes());
    count.copy_from_slice(&samples.to_le_bytes());
    arm
}

const _: () =
    assert!(control::TEL_CHUNK0_ADDR.addr + 4 * tel::CHUNKS_MAX as u16 == control::TEL_COUNT.addr);

/// One TEL burst on the main bus of `chunks` rows, refused before anything
/// is sent unless the servo would stream them on `line`. With `goal` Some
/// the goal write and the arm are staged under HOLD and a broadcast COMMIT
/// (the stream carrier) applies both in the same instant; with None the
/// acked arm write itself carries the stream. `at_carrier` runs right
/// before the carrier goes out, the staged writes behind it, and may talk
/// to the servo: the servo keeps the staged writes until the COMMIT,
/// however long that takes and whatever plain exchange comes between. If
/// it fails the carrier never goes out and the writes stay staged. Frames decode
/// through [`StreamAssembler`], the window judged against the line's
/// floor; corrupt frames never appear (the adapter drops them into garble
/// + a seq hole).
pub(crate) fn exchange_tel_burst<P: Pipe>(
    c: &mut Client<P>,
    id: Id,
    line: TelLine,
    samples: u16,
    goal: Option<(Reg, i32)>,
    chunks: Chunks,
    at_carrier: impl FnOnce(&mut Client<P>) -> Result<()>,
) -> Result<(Vec<TelFrame>, BurstStats)> {
    line.admit(chunks)?;
    let mut asm =
        StreamAssembler::new(chunks, line.floor).context("tel chunks invalid for an arm")?;
    let arm = tel_arm(&chunks, samples);
    let window = stream_window(samples);
    c.set_guard(window + Duration::from_secs(1));
    let reply = match goal {
        Some((reg, value)) => {
            let bytes = value.to_le_bytes();
            c.write_hold(id, reg.addr, &bytes[..reg.width as usize])
                .context("hold goal")?;
            c.write_hold(id, control::TEL_CHUNK0_ADDR.addr, &arm)
                .context("hold tel arm")?;
            let inst = Inst::instruction(Opcode::Commit, 0);
            at_carrier(c)?;
            c.exchange_stream(Id::BROADCAST, inst, &[], window)
        }
        None => {
            let mut p = [0u8; 2 + 4 * tel::CHUNKS_MAX + 2];
            let n = build::write(&mut p, control::TEL_CHUNK0_ADDR.addr, &arm)
                .context("tel arm payload")?;
            let inst = Inst::instruction(Opcode::Write, 0);
            at_carrier(c)?;
            c.exchange_stream(id, inst, &p[..n], window)
        }
    };
    c.set_guard(Duration::from_secs(2));
    let reply = reply?;
    if let Some(ack) = &reply.ack
        && ack.result != Some(ResultCode::Ok)
    {
        bail!("stream arm answered {:?}", ack.result);
    }
    let mut frames = Vec::new();
    for f in &reply.frames {
        asm.push(
            f.result == Some(ResultCode::Stream),
            &f.payload,
            &mut frames,
        );
    }
    let stats = BurstStats {
        frames: reply.frames.len(),
        samples: frames.len(),
        holes: asm.holes() + asm.skipped(),
        garble: reply.garble,
        laps: reply.laps,
        stamp0: asm.first_stamp(),
        ..BurstStats::default()
    };
    if matches!(reply.outcome, Outcome::Timeout { .. }) {
        bail!(
            "tel burst timed out mid-stream ({} of {} samples)",
            stats.samples,
            samples
        );
    }
    Ok((frames, stats))
}

/// The burst handshake's wire moves. The arm has to be atomic - a servo
/// that sees arm=1 before the new duty or chans captures the old one - so
/// duty, chans and arm go out under HOLD and one broadcast COMMIT applies
/// all three. The chans byte is its own one-byte write: the byte after it
/// is a reserved alignment byte that refuses writes. Before them
/// `tel_count` goes to 0: the servo refuses an arm while a TEL count is
/// armed, which it is only while a stream runs (the servo zeroes it when
/// the stream ends).
struct WireBurstIo<'a, P: Pipe> {
    c: &'a mut Client<P>,
    id: Id,
}

impl<P: Pipe> BurstIo for WireBurstIo<'_, P> {
    type Error = anyhow::Error;

    fn arm(&mut self, duty_q15: i16, chans: u8) -> Result<()> {
        write_reg(self.c, self.id, control::TEL_COUNT, 0).context("disarm tel")?;
        self.c
            .write_hold(self.id, burst::wire::DUTY_Q15.addr, &duty_q15.to_le_bytes())
            .context("hold burst duty")?;
        self.c
            .write_hold(self.id, burst::wire::CHANS.addr, &[chans])
            .context("hold burst chans")?;
        self.c
            .write_hold(self.id, burst::wire::ARM.addr, &[1])
            .context("hold burst arm")?;
        self.c.commit().context("commit burst arm")?;
        Ok(())
    }

    fn select_page(&mut self, page: u8) -> Result<()> {
        write_reg(self.c, self.id, burst::wire::PAGE, page as i32)
    }

    fn release(&mut self) -> Result<()> {
        write_reg(self.c, self.id, burst::wire::ARM, 0)
    }

    fn read_burst(&mut self, addr: u16, len: u16) -> Result<Vec<u8>> {
        self.c
            .read(self.id, addr, len)
            .with_context(|| format!("burst read {addr:#06x}"))
    }

    fn pause_ms(&mut self, ms: u32) {
        std::thread::sleep(Duration::from_millis(ms as u64));
    }
}

/// One high-rate capture. The rail, the current-sense zero, the terminal
/// divider bias and the position are read BEFORE the arm: the burst
/// suspends the scan.
pub(crate) fn capture_burst<P: Pipe>(
    c: &mut Client<P>,
    id: Id,
    duty_q15: i16,
    pre_q15: i16,
    chans: u8,
    seated: bool,
) -> Result<Capture> {
    let pre = Pre {
        pre_q15,
        vbus_raw: read_u16(c, id, telemetry::VBUS_RAW)?,
        bias: read_u16(c, id, telemetry::CURRENT_BIAS_COUNTS)?,
        vmotor_bias: read_u16(c, id, telemetry::VMOTOR_BIAS_COUNTS)?,
        pos: read_u16(c, id, telemetry::POS)?,
        seated,
        drive_polarity: read_bool(c, id, config::DRIVE_POLARITY)?,
    };
    let mut io = WireBurstIo { c, id };
    match burst::capture(&mut io, duty_q15, chans, pre, &CaptureCfg::default()) {
        Ok(cap) => Ok(cap),
        Err(burst::Error::Rejected) => bail!("{}", burst::rejected(duty_q15, &arm_seen(c, id)?)),
        Err(e) => bail!("burst capture: {e}"),
    }
}

/// What the servo judged a refused arm by: the rail, the position against
/// the soft limits, the permit, a fault.
fn arm_seen<P: Pipe>(c: &mut Client<P>, id: Id) -> Result<ArmSeen> {
    let tel = read_snapshot(c, id)?;
    let sense = SenseParams {
        shunt_r_mohm: 0,
        gain_milli: 0,
        vmotor_div_top: read_u16(c, id, calib::VMOTOR_DIV_TOP_OHM)?,
        vmotor_div_bot: read_u16(c, id, calib::VMOTOR_DIV_BOT_OHM)?,
        vdd_mv: read_u16(c, id, calib::VDD_MV)?,
    };
    Ok(ArmSeen {
        vbus_counts: tel.vbus_counts,
        mv_per_count: units::volts_per_count(&sense) * 1000.0,
        pos: tel.pos,
        soft: travel(
            (
                read_i32(c, id, config::POS_MIN_SOFT_COUNTS)?,
                read_i32(c, id, config::POS_MAX_SOFT_COUNTS)?,
            ),
            (
                read_i32(c, id, config::POS_MIN_PHYS_COUNTS)?,
                read_i32(c, id, config::POS_MAX_PHYS_COUNTS)?,
            ),
        ),
        limit_flags: tel.limit_flags,
        fault_flags: tel.fault_flags,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::instrument::frame::{RowBytes, TEL_RAW, table_row, window_valid};
    use crate::instrument::limits::PERMIT_REFRESH_MS;
    use crate::rig::testkit::Rig;
    use osc_client::fake::{FakePipe, TickFlags, tel_sample};
    use osc_protocol::tel::Chunk;

    /// The static-load row and the rest row the notebooks stream.
    const TEL_LOAD: Chunks = Chunks::one(0x060, 12);
    const TEL_REST: Chunks = Chunks::one(0x05e, 12);

    fn fake(rate: BaudRate) -> (Client<FakePipe>, Id) {
        let pipe = FakePipe::new(rate, &[1]);
        (Client::connect(pipe).unwrap(), Id::new(1))
    }

    /// One burst on the line as the servo reads it now.
    fn burst(
        c: &mut Client<FakePipe>,
        id: Id,
        samples: u16,
        goal: Option<(Reg, i32)>,
        chunks: Chunks,
    ) -> Result<(Vec<TelFrame>, BurstStats)> {
        let line = TelLine::read(c, id)?;
        exchange_tel_burst(c, id, line, samples, goal, chunks, |_| Ok(()))
    }

    /// Admission refuses a line under 3 M before anything else, then the
    /// arm rules, then the servo's row limit.
    #[test]
    fn chunks_the_servo_would_not_stream_say_why() {
        let err = |c, b, max| admit_tel_chunks(c, b, max).unwrap_err().to_string();
        assert_eq!(
            err(TEL_RAW, BaudRate::B2000000, 12),
            "TEL streams at 3 Mbaud only and the bus runs at 2000 kbaud: raise the bus rate to \
             3M, and use a short cable with good contacts"
        );
        assert_eq!(
            admit_tel_chunks(TEL_RAW, BaudRate::B3000000, 12).unwrap(),
            TEL_RAW
        );
        assert_eq!(
            err(Chunks::one(0x04d, 2), BaudRate::B3000000, 12),
            "TEL chunks 0x4d+2 are not a row: each chunk starts and ends on an even address \
             below 1024, the first one is not empty, and the row is at most 12 B"
        );
        assert_eq!(
            err(TEL_RAW, BaudRate::B3000000, 8),
            "TEL chunks 0x5e+2,0x64+10 make 12 B rows; the servo streams rows of at most 8 B (its \
             tel_row_bytes_max, protocol sec 5.6)"
        );
        assert!(err(Chunks::NONE, BaudRate::B3000000, 12).contains("not a row"));
    }

    /// The limit comes off the servo's own identity block, and a line
    /// under 3 M is refused before the arm goes out: the chunk registers
    /// and `tel_count` still read zero.
    #[test]
    fn a_burst_under_three_megabaud_is_refused_before_the_arm() {
        let (mut c, id) = fake(BaudRate::B1000000);
        let line = TelLine::read(&mut c, id).unwrap();
        assert_eq!((line.baud, line.row_bytes_max), (BaudRate::B1000000, 12));
        assert!(!identity(&mut c, id).unwrap().experiment());
        let Err(refused) = burst(&mut c, id, 16, None, TEL_RAW) else {
            panic!("a burst armed at 1 M");
        };
        assert!(
            refused
                .to_string()
                .starts_with("TEL streams at 3 Mbaud only"),
            "{refused}"
        );
        let regs = c.read(id, control::TEL_CHUNK0_ADDR.addr, 10).unwrap();
        assert_eq!(regs, [0; 10]);
    }

    /// A burst through the in-process servo stack decodes, field for field,
    /// the table bytes its rows copied from the sim's samples: the rows the
    /// notebooks stream, the rail estimate in a second chunk, a row with
    /// `tick_flags`, and one with the boot reference, which the sim never
    /// seeds. The window is the servo's `i_window_min_ticks` on the
    /// duty, or the flags themselves.
    #[test]
    fn bursts_decode_what_the_servo_copied() {
        use telemetry as t;
        let one = |r: Reg| Chunk::new(r.addr, r.width as u16);
        for chunks in [
            TEL_RAW,
            TEL_LOAD,
            TEL_REST,
            Chunks::two(Chunk::new(0x06a, 8), one(t::VBUS_COUNTS)),
            Chunks::two(Chunk::new(0x05e, 4), one(t::TICK_FLAGS)),
            Chunks::two(Chunk::new(0x05e, 4), one(t::VREF_RAW)),
        ] {
            let (mut c, id) = fake(BaudRate::B3000000);
            let floor = read_u16(&mut c, id, calib::I_WINDOW_MIN_TICKS).unwrap();
            let (frames, st) = burst(&mut c, id, 40, None, chunks).unwrap();
            assert_eq!((frames.len(), st.holes), (40, 0), "{chunks:?}");
            let sel = |r: Reg| chunks.offset(r.addr, r.width as u16).is_some();
            for f in &frames {
                let (s, vbus) = {
                    let s = tel_sample(f.tick as u32);
                    (s.tick, s.vbus_counts)
                };
                let duty = sel(t::DUTY_TICKS).then_some(s.duty_ticks);
                let want = TelFrame {
                    tick: f.tick,
                    window_valid: if sel(t::TICK_FLAGS) {
                        s.tick_flags.contains(TickFlags::I_VALID)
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
                    vref_raw: sel(t::VREF_RAW).then_some(0),
                    row: RowBytes::new(&table_row(chunks, |tb| {
                        tb.telemetry.tick = s;
                        tb.telemetry.estimates.vbus_counts = vbus;
                    })),
                    ..TelFrame::default()
                };
                assert_eq!(*f, want, "{chunks:?}");
            }
            let armed = c.read(id, control::TEL_CHUNK0_ADDR.addr, 8).unwrap();
            assert_eq!(armed, chunks.to_le_bytes(), "one write set the row");
        }
    }

    /// A goal rides the stream's COMMIT: the duty lands with the arm.
    #[test]
    fn a_goal_lands_with_the_arm() {
        let (mut c, id) = fake(BaudRate::B3000000);
        let goal = Some((control::GOAL_DUTY, -6553));
        let (frames, _) = burst(&mut c, id, 32, goal, TEL_RAW).unwrap();
        assert_eq!(frames.len(), 32);
        let duty = read_u16(&mut c, id, control::GOAL_DUTY).unwrap() as i16;
        assert_eq!(duty, -6553);
    }

    #[test]
    fn chunks_parse_as_the_user_writes_them() {
        assert_eq!(parse_tel_chunks("raw").unwrap(), TEL_RAW);
        assert_eq!(parse_tel_chunks("0x5e+2,0x64+10").unwrap(), TEL_RAW);
        assert_eq!(parse_tel_chunks("0x60+12").unwrap(), TEL_LOAD);
        assert_eq!(parse_tel_chunks("94+12").unwrap(), TEL_REST);
        assert_eq!(parse_tel_chunks(&chunks_text(&TEL_RAW)).unwrap(), TEL_RAW);
        assert!(parse_tel_chunks("0x50").is_err());
        assert!(parse_tel_chunks("0x4c+2,0x50+2,0x54+2").is_err());
        assert!(parse_tel_chunks("0x51+2").is_err());
    }

    /// The arm is the chunks then the count, LE: one 10 B WRITE at
    /// `tel_chunk0_addr`.
    #[test]
    fn the_arm_is_the_chunks_then_the_count() {
        assert_eq!(
            tel_arm(&TEL_RAW, 4000),
            [0x5e, 0x00, 2, 0, 0x64, 0x00, 10, 0, 0xA0, 0x0F]
        );
    }

    /// The servo zeroes `tel_count` when a stream's LAST frame leaves, so
    /// the burst arm after a stream commits; the arm's own disarm write
    /// finds it at 0 already.
    #[test]
    fn a_burst_arm_after_a_stream_finds_tel_disarmed() {
        let (mut c, id) = fake(BaudRate::B3000000);
        let (frames, _) = burst(&mut c, id, 48, None, TEL_RAW).unwrap();
        assert_eq!(frames.len(), 48);
        assert_eq!(read_u16(&mut c, id, control::TEL_COUNT).unwrap(), 0);
        WireBurstIo { c: &mut c, id }
            .arm(8192, burst::CHANS_DIFF)
            .unwrap();
        assert_eq!(read_u16(&mut c, id, control::TEL_COUNT).unwrap(), 0);
        assert_eq!(read_u16(&mut c, id, burst::wire::DUTY_Q15).unwrap(), 8192);
        assert_eq!(c.read(id, burst::wire::ARM.addr, 1).unwrap(), [1]);
        assert_eq!(
            c.read(id, burst::wire::CHANS.addr, 1).unwrap(),
            [burst::CHANS_DIFF]
        );
    }

    /// A value goes out LE, truncated to the field's width: a negative duty
    /// reads back as itself, a one-byte field takes one byte.
    #[test]
    fn writes_truncate_by_width() {
        let (mut c, id) = fake(BaudRate::B1000000);
        write_reg(&mut c, id, control::GOAL_DUTY, -9000).unwrap();
        assert_eq!(
            read_u16(&mut c, id, control::GOAL_DUTY).unwrap() as i16,
            -9000
        );
        write_reg(&mut c, id, control::MODE, 0x100).unwrap();
        assert_eq!(c.read(id, control::MODE.addr, 1).unwrap(), [0]);
    }

    #[test]
    fn telemetry_span_covers_the_region_through_the_floor() {
        assert_eq!(TEL_BASE, 0x010);
        assert_eq!(TEL_LEN, 0x74);
    }

    #[test]
    fn a_held_permit_refuses_a_stream_it_would_lapse_inside() {
        let mut l = Lease::new(false, false);
        l.state.wrote(control::TORQUE_ENABLE, 1, 0.0);
        l.state.wrote(control::STALL_PERMIT, 1, 0.0);
        assert!(l.check_stream(15_000).is_ok(), "750 ms");
        assert!(l.check_stream(15_020).is_err());
        l.state.wrote(control::TORQUE_ENABLE, 0, 0.0);
        assert!(
            l.check_stream(u16::MAX.into()).is_ok(),
            "torque off holds nothing"
        );
    }

    /// Torque on feeds the lease of the image: the permit after the enable
    /// when the run holds one on the production image, the dead-man before
    /// it always on the experiment image; the keep rewrites the same register once due, a
    /// stream of any length rides the dead-man, and torque off drops both.
    #[test]
    fn torque_on_feeds_the_lease_of_the_image() {
        let on = (control::TORQUE_ENABLE, 1);
        let permit = (control::STALL_PERMIT, 1);
        let deadman = (control::BUS_DEADMAN_TICKS, DEADMAN_TICKS as i32);
        for (experiment, hold, feed) in [
            (false, false, None),
            (false, true, Some(permit)),
            (true, false, Some(deadman)),
            (true, true, Some(deadman)),
        ] {
            let mut b = Rig::bench();
            b.experiment = experiment;
            let mut l = Lease::new(hold, b.experiment().unwrap());
            l.torque_on(&mut b).unwrap();
            let want: Vec<_> = if experiment {
                feed.into_iter().chain([on]).collect()
            } else {
                [on].into_iter().chain(feed).collect()
            };
            assert_eq!(b.writes, want, "experiment {experiment} hold {hold}");
            b.writes.clear();
            l.keep(&mut b).unwrap();
            assert!(b.writes.is_empty(), "nothing due yet");
            b.sleep(PERMIT_REFRESH_MS);
            l.keep(&mut b).unwrap();
            assert_eq!(b.writes, feed.into_iter().collect::<Vec<_>>());
            assert_eq!(l.check_stream(60_000).is_ok(), experiment || !hold);
            b.writes.clear();
            l.write(&mut b, control::TORQUE_ENABLE, 0).unwrap();
            b.sleep(PERMIT_REFRESH_MS);
            l.keep(&mut b).unwrap();
            assert_eq!(b.writes, vec![(control::TORQUE_ENABLE, 0)]);
        }
    }

    #[test]
    fn stream_window_covers_the_burst_with_margin() {
        // 3000 samples = 150 ms of ticks: window must exceed that span
        assert!(stream_window(3000) > Duration::from_millis(150));
        // the biggest arm still fits under the raised pipe guard
        assert!(stream_window(u16::MAX) < Duration::from_secs(5));
    }
}
