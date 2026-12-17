//! Register addresses the captures read and write, by name from
//! osc-servo-abi's control table: a name the table lacks or holds twice, or
//! a width it does not give the field, fails the build.

use osc_servo_abi::control_table::descriptor::FieldDesc;
use osc_servo_abi::table::ControlTable;

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Reg {
    pub addr: u16,
    pub width: u8,
}

const fn same(a: &str, b: &str) -> bool {
    let (a, b) = (a.as_bytes(), b.as_bytes());
    if a.len() != b.len() {
        return false;
    }
    let mut i = 0;
    while i < a.len() {
        if a[i] != b[i] {
            return false;
        }
        i += 1;
    }
    true
}

const fn desc(name: &str) -> FieldDesc {
    let fields = &ControlTable::FIELDS;
    let mut found: Option<FieldDesc> = None;
    let mut i = 0;
    while i < fields.len() {
        if same(fields[i].name, name) {
            assert!(found.is_none(), "a field name the table holds twice");
            found = Some(fields[i]);
        }
        i += 1;
    }
    match found {
        Some(f) => f,
        None => panic!("{}", name),
    }
}

/// The field `name`, which the table holds `width` B wide.
const fn field(name: &str, width: u8) -> Reg {
    let f = desc(name);
    assert!(f.width == width as u16, "a field of another width");
    Reg {
        addr: f.addr,
        width,
    }
}

/// `first..=last` in one run of `width` B.
const fn span(first: &str, last: &str, width: u8) -> Reg {
    let (f, l) = (desc(first), desc(last));
    assert!(
        l.addr + l.width == f.addr + width as u16,
        "a span of another width"
    );
    Reg {
        addr: f.addr,
        width,
    }
}

pub mod config {
    use super::{Reg, field};

    /// The first field past the bus settings.
    pub const POS_MIN_PHYS_COUNTS: Reg = field("pos_min_phys_counts", 4);
    pub const POS_MAX_PHYS_COUNTS: Reg = field("pos_max_phys_counts", 4);
    pub const POS_MIN_SOFT_COUNTS: Reg = field("pos_min_soft_counts", 4);
    pub const POS_MAX_SOFT_COUNTS: Reg = field("pos_max_soft_counts", 4);
    pub const POS_DEADBAND_COUNTS: Reg = field("pos_deadband_counts", 2);
    pub const CURRENT_LIMIT_COUNTS: Reg = field("current_limit_counts", 2);
    /// 0 = a stall latches a fault, 1 = it folds the limit to the
    /// yield current.
    pub const STALL_RESPONSE: Reg = field("stall_response", 1);
    pub const DRIVE_POLARITY: Reg = field("drive_polarity", 1);
    pub const STALL_TIME_TICKS: Reg = field("stall_time_ticks", 4);
    /// The yield current: a press over it on a still shaft trips and
    /// folds to it; 0 reads as the limit.
    pub const YIELD_CURRENT_COUNTS: Reg = field("yield_current_counts", 2);
    /// The fold holds while the held current reads this or more.
    pub const STALL_RELEASE_COUNTS: Reg = field("stall_release_counts", 2);
    /// The collision trip on the disturbance estimate; `u16::MAX` (the boot
    /// value) trips nothing.
    pub const COLLISION_TRIP_COUNTS: Reg = field("collision_trip_counts", 2);
    /// Centi-C where the winding estimate latches the overtemperature
    /// fault: the one thermal limit.
    pub const CUTOFF_CC: Reg = field("cutoff_cc", 2);
}

pub mod calib {
    use super::{Reg, field, span};

    pub const R_Q12: Reg = field("r_q12", 2);
    /// The pot stops.
    pub const RAW_MIN: Reg = field("raw_min", 2);
    pub const RAW_MAX: Reg = field("raw_max", 2);
    /// The board NTC's counts-to-centi-C quadratic about its reference.
    pub const NTC_RAW_REF: Reg = field("ntc_raw_ref", 2);
    pub const NTC_T_REF_CC: Reg = field("ntc_t_ref_cc", 2);
    pub const NTC_K1_Q88: Reg = field("ntc_k1_q88", 2);
    pub const NTC_K2_Q24: Reg = field("ntc_k2_q24", 2);
    pub const SHUNT_R_MOHM: Reg = field("shunt_r_mohm", 2);
    pub const SHUNT_GAIN_MILLI: Reg = field("shunt_gain_milli", 2);
    pub const VMOTOR_DIV_TOP_OHM: Reg = field("vmotor_div_top_ohm", 2);
    pub const VMOTOR_DIV_BOT_OHM: Reg = field("vmotor_div_bot_ohm", 2);
    pub const VDD_MV: Reg = field("vdd_mv", 2);
    pub const TICK_HZ: Reg = field("tick_hz", 2);
    pub const I_WINDOW_MIN_TICKS: Reg = field("i_window_min_ticks", 2);
    pub const VBUS_DIV_TOP_OHM: Reg = field("vbus_div_top_ohm", 2);
    pub const VBUS_DIV_BOT_OHM: Reg = field("vbus_div_bot_ohm", 2);
    pub const RAIL_DROP_MV: Reg = field("rail_drop_mv", 2);
    /// The PWM period, compare counts: TEL `duty_counts`' full scale. RO.
    pub const PWM_PERIOD_TICKS: Reg = field("pwm_period_ticks", 2);
    /// The board facts (protocol sec 5.5), all RO, lie in `NTC_SITE..=
    /// SHUNT_SETTLE_Q4` among the board's other words: one READ. `NTC_SITE`
    /// 0 is an image older than them.
    pub const BOARD: Reg = span("ntc_site", "shunt_settle_q4", 111);
    /// 1 air, 2 motor can.
    pub const NTC_SITE: Reg = field("ntc_site", 1);
    pub const BRIDGE_MIN_TICKS: Reg = field("bridge_min_ticks", 2);
    pub const I_SETTLE_START_TICKS: Reg = field("i_settle_start_ticks", 2);
    /// 24 LE u16 Q15 words: the board's table, then 0s.
    pub const I_SETTLE_Q15: Reg = field("i_settle_q15", 48);
    pub const OC_TRIP_MA: Reg = field("oc_trip_ma", 2);
    pub const OC_TRIP_US: Reg = field("oc_trip_us", 2);
    pub const RAIL_SOURCE_MOHM: Reg = field("rail_source_mohm", 2);
    pub const WINDOW_SCALE_Q15: Reg = field("window_scale_q15", 2);
    /// i16.
    pub const TERMINAL_OFFSET_Q4: Reg = field("terminal_offset_q4", 2);
    pub const BRAKE_LOOP_MOHM: Reg = field("brake_loop_mohm", 2);
    pub const CREST_SAMPLE_TICKS: Reg = field("crest_sample_ticks", 2);
    pub const SHUNT_ON_LAG_Q4: Reg = field("shunt_on_lag_q4", 2);
    pub const TAP_ON_LAG_Q4: Reg = field("tap_on_lag_q4", 2);
    pub const OFF_LAG_Q4: Reg = field("off_lag_q4", 2);
    pub const SHUNT_SETTLE_Q4: Reg = field("shunt_settle_q4", 2);
}

pub mod control {
    use super::{Reg, field, span};

    pub const TORQUE_ENABLE: Reg = field("torque_enable", 1);
    /// Deliberate stall: drops the stall trip and the endstop band, keeps the
    /// current limit and the thermal cutoff. RAM only, cleared by a reboot.
    /// Firmware that leases it grants about a second per write of true with
    /// torque on, and drops it on torque off
    /// ([`crate::instrument::limits::PermitLease`]).
    pub const STALL_PERMIT: Reg = field("stall_permit", 1);
    pub const MODE: Reg = field("mode", 1);
    pub const GOAL_DUTY: Reg = field("goal_duty", 2);
    /// Linearized counts, the soft limits' unit.
    pub const GOAL_POSITION: Reg = field("goal_position", 4);
    pub const GOAL_VELOCITY: Reg = field("goal_velocity", 4);
    pub const GOAL_CURRENT: Reg = field("goal_current", 2);
    /// Bus dead-man, kernel ticks: on the experiment image a nonzero value
    /// under torque counts down to a `deadman` fault unless an instruction
    /// reloads it or a TEL burst holds it; the production image ignores it
    /// ([`crate::instrument::limits::DEADMAN_TICKS`]).
    pub const BUS_DEADMAN_TICKS: Reg = field("bus_deadman_ticks", 2);
    pub const BURST_DUTY_Q15: Reg = field("burst_duty_q15", 2);
    pub const BURST_ARM: Reg = field("burst_arm", 1);
    pub const BURST_PAGE: Reg = field("burst_page", 1);
    /// Extras behind the shunt: bit 0 vmotor_a, bit 1 vmotor_b, bit 2 vbus.
    /// Latched at the arm; values above 7 reject with Validation.
    pub const BURST_CHANS: Reg = field("burst_chans", 1);
    /// The TEL row's chunks, then the arm: one WRITE of all five
    /// ([`osc_protocol::tel::Chunks::to_le_bytes`] + `tel_count`) sets the row
    /// and starts the burst.
    pub const TEL_CHUNK0_ADDR: Reg = field("tel_chunk0_addr", 2);
    /// Nonzero only while a burst is armed or streaming.
    pub const TEL_COUNT: Reg = field("tel_count", 2);
    /// The loop-margin stimulus (protocol sec 5.6): the triangle's slope,
    /// Q8.8 c/s per medium period, and its half-period, medium periods; 0
    /// in either is off. Volatile, and the servo never clears them.
    pub const BENCH_INJECT_ACCEL_Q88: Reg = field("bench_inject_accel_q88", 2);
    pub const BENCH_INJECT_HALF_PERIODS: Reg = field("bench_inject_half_periods", 2);
    /// Both stimulus fields, slope low: one write sets or zeroes them.
    pub const INJECT: Reg = span("bench_inject_accel_q88", "bench_inject_half_periods", 4);
}

/// BURST readback section, all RO. One READ of `PAGE_ECHO..=RESTORE_DIR` is
/// 252 B: the selected page plus the whole header.
pub mod burst {
    use super::{Reg, field};

    pub const PAGE_ECHO: Reg = field("burst_page_echo", 1);
    pub const STATE: Reg = field("burst_state", 1);
    /// 120 LE u16 raw shunt codes.
    pub const SAMPLES: Reg = field("burst_samples", 240);
    pub const SAMPLES_LEN: Reg = field("burst_samples_len", 2);
    pub const STEP_INDEX: Reg = field("burst_step_index", 2);
    pub const START_CNT: Reg = field("burst_start_cnt", 2);
    pub const PWM_PERIOD_TICKS: Reg = field("burst_pwm_period_ticks", 2);
    pub const START_DIR: Reg = field("burst_start_dir", 1);
    pub const RESTORE_DIR: Reg = field("burst_restore_dir", 1);
    /// One past the page READ, constant for the capture: the mask it used
    /// and its frame length (1 + popcount).
    pub const CHANS_ECHO: Reg = field("burst_chans_echo", 1);
    pub const FRAME_LEN: Reg = field("burst_frame_len", 1);
}

pub mod telemetry {
    use super::{Reg, field};

    pub const FAULT_FLAGS: Reg = field("fault_flags", 1);
    pub const FAULT_CODE: Reg = field("fault_code", 1);
    /// Which estimate `OMEGA_HAT_Q16` is: 0 the pot observer, 1 the
    /// back-EMF boxcar.
    pub const OMEGA_HAT_SRC: Reg = field("omega_hat_src", 1);
    /// The tick block, `I_TICK_COUNTS..=SAMPLE_TICK`, written every control
    /// tick: what a TEL row's first chunk copies.
    pub const I_TICK_COUNTS: Reg = field("i_tick_counts", 2);
    pub const VDIFF_COUNTS: Reg = field("vdiff_counts", 2);
    /// Signed PWM compare counts; full scale is `calib::PWM_PERIOD_TICKS`.
    pub const DUTY_TICKS: Reg = field("duty_ticks", 2);
    pub const POS: Reg = field("pos", 2);
    pub const CURRENT_TROUGH: Reg = field("current_trough", 2);
    pub const CURRENT_RAW: Reg = field("current_raw", 2);
    pub const VMOTOR_A: Reg = field("vmotor_a", 2);
    pub const VMOTOR_B: Reg = field("vmotor_b", 2);
    pub const VBUS_RAW: Reg = field("vbus_raw", 2);
    pub const NTC_RAW: Reg = field("ntc_raw", 2);
    /// The chip's 1.2 V reference, read once at boot (REFS, not the tick
    /// block); 0 = no reading.
    pub const VREF_RAW: Reg = field("vref_raw", 2);
    /// `osc_servo_abi::table::telemetry::TickFlags` bits.
    pub const TICK_FLAGS: Reg = field("tick_flags", 2);
    /// Published at the medium step: a TEL row carries it as last
    /// published, up to a tick old.
    pub const VBUS_COUNTS: Reg = field("vbus_counts", 2);
    /// The observer's position, linearized counts in Q16, and its speed.
    pub const THETA_HAT_Q16: Reg = field("theta_hat_q16", 4);
    pub const OMEGA_HAT_Q16: Reg = field("omega_hat_q16", 4);
    /// The current limit in force after every fold.
    pub const I_LIM_COUNTS: Reg = field("i_lim_counts", 2);
    pub const T_WINDING_CC: Reg = field("t_winding_cc", 2);
    pub const CURRENT_BIAS_COUNTS: Reg = field("current_bias_counts", 2);
    pub const VMOTOR_BIAS_COUNTS: Reg = field("vmotor_bias_counts", 2);
    /// What shaped the command; bit 3 the stall permit lease is live.
    pub const LIMIT_FLAGS: Reg = field("limit_flags", 1);
    /// Smallest duty whose drive window the shunt reads, Q15: where the
    /// OpenLoop ceiling restarts and its blind band begins; 0 = not
    /// published.
    pub const WINDOW_FLOOR_Q15: Reg = field("window_floor_q15", 2);
    /// TEL rows the servo dropped because both stream buffers were waiting
    /// for the wire; wraps.
    pub const TEL_DROP_COUNT: Reg = field("tel_drop_count", 2);
    /// The velocity loop's reference as it reads it, csQ16; 0 on an image
    /// that carries no stimulus.
    pub const BENCH_OMEGA_REF_Q16: Reg = field("bench_omega_ref_q16", 4);
}
