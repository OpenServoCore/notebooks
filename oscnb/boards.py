"""The board registry: one entry per physical controller board.

A board is the measurement chain between the motor and the firmware: the
shunt and its amplifier, the terminal and rail dividers, the bias node the
taps return to, the NTC, the ADC and its reference, and the PWM timer the
drive windows are counted on. The entry holds the parts' nominal values and the
conversions from counts to volts and amps that follow from them. The
measured conversions are the stage 1 results, read from the results files,
and the firmware takes its constants from those; nothing measured is typed
in here. Beside the nominal values an entry may carry a board's compiled
firmware constants that a notebook replaying the image's integer arithmetic
needs (the settle gain table and the bridge's shortest pulse). They are
copied from the firmware's board config, named with the revisions they were
checked at, and are no measurement of record.

Authority: every capture's meta.json carries a `sense` block read from the
servo at capture time, and `check_meta` fails loudly when a capture was
taken on parts other than the entry declares. A capture of an image that
publishes its board facts (CALIB's board block, protocol sec 5.5) also
carries a `board` block, and `check_meta` holds the entry's compiled
constants to it. Never edit a number here to silence either error; fix the
entry or the selection.
"""
import os
from dataclasses import dataclass
from itertools import takewhile

import numpy as np


@dataclass(frozen=True)
class Board:
    key: str
    label: str
    uid: str
    # current chain: the shunt and the op-amp gain, nominal
    shunt_mohm: int
    shunt_tcr_ppm_per_c: int   # the shunt's rated temperature coefficient, a drift bound the firmware cannot see
    gain_milli: int
    # terminal taps, top to the terminal, bottom returned to the VB bias node
    vmotor_div_top: int
    vmotor_div_bot: int
    bias_top: int
    bias_bot: int
    bias_nom_counts: int
    # supply rail tap, to ground, no bias
    vbus_div_top: int
    vbus_div_bot: int
    rail_drop_mv: int
    # board NTC: pull-up to VDD, the part's R25 and beta
    ntc_pullup_ohm: int
    ntc_r25_ohm: int
    ntc_beta: int
    # op-amp input pull-ups to VDD, one on each input, which set the inputs' common mode;
    # 0 on a board without them
    opa_pullup_ohm: int = 0
    # converter and timer
    vdd_mv: int = 3300
    vref_v: float = 1.2       # the chip's internal reference, CH32V006 datasheet nominal
    adc_counts: int = 4096
    tick_hz: int = 20_000
    pwm_arr: int = 1200          # the counter's crest; a window is `drive_ticks` either side of it
    i_window_min_ticks: int = 64
    v_window_min_ticks: int = 93
    # the firmware's compiled board constants, not measurements: the settle
    # gain the image multiplies a shunt sample by, Q15 words in 8-tick bands
    # of drive width from the start, 1 past the table, the bridge's
    # shortest pulse, under which a drive is no pulse, and the supply's
    # source resistance the image seeds the rail fold's slope for. Copied
    # from the board config for a notebook that replays the image's integers
    # and for the rail fold's rule, and the record of the images historical
    # captures ran; a capture's `board` block is checked against them. None
    # on a board whose board config is not copied here
    i_settle_start_ticks: int | None = None
    i_settle_q15: tuple | None = None
    bridge_min_ticks: int | None = None
    rail_source_mohm: int | None = None
    notes: str = ""

    # --- volts ---
    @property
    def v_adc_per_count(self):
        return self.vdd_mv / 1e3 / self.adc_counts

    @property
    def div_ratio(self):
        """r in the tap formula V_term = r x tap - (r - 1) x VB."""
        return (self.vmotor_div_top + self.vmotor_div_bot) / self.vmotor_div_bot

    @property
    def v_term_per_count(self):
        """Terminal volts per count of tap difference; vA - vB is bias free."""
        return self.v_adc_per_count * self.div_ratio

    @property
    def vbus_ratio(self):
        return (self.vbus_div_top + self.vbus_div_bot) / self.vbus_div_bot

    @property
    def v_rail_per_count(self):
        return self.v_adc_per_count * self.vbus_ratio

    @property
    def vb_nom_v(self):
        return self.vdd_mv / 1e3 * self.bias_bot / (self.bias_top + self.bias_bot)

    # --- amps ---
    @property
    def a_per_count(self):
        return self.v_adc_per_count / (self.gain_milli / 1e3 * self.shunt_mohm / 1e3)

    @property
    def counts_per_a(self):
        return 1 / self.a_per_count

    # --- duty ---
    def drive_ticks(self, q15):
        """The drive window's half-width for a Q15 duty: (|d| x arr + 2^14) >> 15."""
        return (np.abs(np.asarray(q15, dtype=np.int64)) * self.pwm_arr + (1 << 14)) >> 15

    def duty_pct_of_ticks(self, ticks):
        return np.asarray(ticks, float) * 100 / self.pwm_arr

    @property
    def i_floor_pct(self):
        return self.duty_pct_of_ticks(self.i_window_min_ticks)

    @property
    def v_floor_pct(self):
        return self.duty_pct_of_ticks(self.v_window_min_ticks)

    def settle_q15(self, ticks):
        """The image's settle gain at drive half-widths `ticks`, its Q15
        words: the 8-tick band from the start, 1 << 15 past the table."""
        if self.i_settle_q15 is None:
            raise ValueError(f"{self.key}: no settle gain table recorded")
        q15 = np.asarray(self.i_settle_q15, np.int64)
        start = self.i_settle_start_ticks
        band = np.maximum(np.asarray(ticks, np.int64) - start, 0) >> 3
        inside = q15[np.minimum(band, len(q15) - 1)]
        return np.where(band < len(q15), inside, 1 << 15).astype(np.int64)

    def settle_gain(self, ticks):
        """The settle gain as a ratio at half-widths `ticks`."""
        return self.settle_q15(np.asarray(ticks, float).astype(np.int64)) / 32768.0

    # --- conversions ---
    def term_v(self, tap_counts, vb_counts):
        """Absolute terminal volts from one tap against the bias node."""
        r = self.div_ratio
        return (r * np.asarray(tap_counts, float) - (r - 1) * np.asarray(vb_counts, float)) * self.v_adc_per_count

    def diff_v(self, tap_a_counts, tap_b_counts):
        """Terminal to terminal volts, bias free."""
        return (np.asarray(tap_a_counts, float) - np.asarray(tap_b_counts, float)) * self.v_term_per_count

    def amps(self, current_raw, zero_counts):
        return (np.asarray(current_raw, float) - zero_counts) * self.a_per_count

    def vdd_v(self, vref_raw):
        """VDD from the chip's 1.2 V reference as the ADC reads it (`vref_raw`,
        the servo's boot reading, or a TEL row's on older firmware). The ADC's
        reference is VDD, so a count is VDD / 4096 and the 1.2 V reference
        reads lower as VDD rises. A 0 (the servo holds no reading) or a missing
        value (None, NaN) is no figure: NaN, as an empty CSV cell reads."""
        r = np.asarray(np.nan if vref_raw is None else vref_raw, float)
        with np.errstate(divide="ignore", invalid="ignore"):
            v = self.vref_v * self.adc_counts / r
        return np.where(r > 0, v, np.nan)[()]

    def rail_v(self, vbus_raw, vref_raw=None):
        """Rail volts from the raw rail tap (`vbus_raw` in a TEL row). The
        tap is a share of VDD, so with `vref_raw` the measured VDD replaces the
        nominal one, and the reading stays right when the regulator drops out.
        Where `vref_raw` gives no figure (None, 0, NaN) the nominal VDD stands."""
        v = np.asarray(vbus_raw, float) * self.v_rail_per_count
        if vref_raw is None:
            return v
        nominal = self.vdd_mv / 1e3
        vdd = self.vdd_v(vref_raw)
        return v * np.where(np.isnan(vdd), nominal, vdd) / nominal

    def ntc_ohm(self, ntc_raw):
        """The NTC's resistance from its raw count, pull-up to VDD."""
        raw = np.asarray(ntc_raw, float)
        return self.ntc_pullup_ohm * raw / (self.adc_counts - raw)

    def ntc_c_beta(self, ntc_raw):
        """The NTC's temperature from the part's beta, degrees C."""
        r = self.ntc_ohm(ntc_raw)
        inv = 1 / 298.15 + np.log(r / self.ntc_r25_ohm) / self.ntc_beta
        return 1 / inv - 273.15

    # --- guard ---
    @property
    def sense(self):
        """The meta.json `sense` block a capture on this board carries."""
        return {"shunt_r_mohm": self.shunt_mohm, "gain_milli": self.gain_milli,
                "vmotor_div_top": self.vmotor_div_top, "vmotor_div_bot": self.vmotor_div_bot,
                "vdd_mv": self.vdd_mv}

    @property
    def board(self):
        """The compiled constants copied here, by the names a capture's
        `board` block gives them, the settle table without its zero fill;
        a constant not copied is left out."""
        words = {"bridge_min_ticks": self.bridge_min_ticks,
                 "i_settle_start_ticks": self.i_settle_start_ticks,
                 "i_settle_q15": self.i_settle_q15,
                 "rail_source_mohm": self.rail_source_mohm}
        return {k: v for k, v in words.items() if v is not None}

    def check_meta(self, meta, where=""):
        got = {k: meta["sense"].get(k) for k in self.sense}
        if got != self.sense:
            raise ValueError(f"{where}: meta.json sense {got} != board {self.key} {self.sense}")
        # no block: a capture from before osc-lab recorded it; ntc_site 0: an image older than it
        block = meta.get("board") or {}
        if not block.get("ntc_site"):
            return
        got = {k: block.get(k) for k in self.board}
        if "i_settle_q15" in got:
            got["i_settle_q15"] = tuple(takewhile(bool, got["i_settle_q15"] or ()))
        if got != self.board:
            raise ValueError(f"{where}: meta.json board {got} != board {self.key} {self.board}")


BOARDS = {
    "dev-v006-2A-D": Board(
        key="dev-v006-2A-D",
        label="osc-dev-v006 rev 2A, board D",
        uid="cdabf60e22bce576",
        shunt_mohm=60, shunt_tcr_ppm_per_c=50, gain_milli=14_884,
        vmotor_div_top=6_400, vmotor_div_bot=1_600,
        bias_top=430, bias_bot=100, bias_nom_counts=773,
        vbus_div_top=6_400, vbus_div_bot=1_600, rail_drop_mv=250,
        ntc_pullup_ohm=10_000, ntc_r25_ohm=10_000, ntc_beta=3950,
        opa_pullup_ohm=1_500,
        i_window_min_ticks=64, v_window_min_ticks=93,
        # compiled firmware constants, not measurements: open-servo-core
        # firmware/boards/osc-dev-v006/app/src/main.rs, `i_settle_gain` and
        # `bridge_min_ticks`, the same words at b7b51ee0 and 1a35457f, the
        # images the window-term captures ran
        i_settle_start_ticks=40,
        i_settle_q15=(37138, 35303, 34342, 33918, 33643, 33470, 33374, 33259,
                      33213, 33156, 33103, 33052, 33020, 32982, 32938, 32900,
                      32868, 32841, 32824, 32806, 32785),
        bridge_min_ticks=27,
        # firmware/boards/osc-dev-v006/board.toml, protection rail_source_mohm:
        # about what a USB lead and its connectors add
        rail_source_mohm=800,
        notes="Rs1 60 mOhm, a JIERR JER1206F1R060 metal alloy 1206 part, 1 %, 50 ppm per C, 1 W to 70 C, on Kelvin pads, with the bare op-amp at Rf 6k4 / Rg 430. Terminal taps 6k4 over 1k6 "
              "returned to the VB node from 430 / 100. VSNS 6k4 / 1k6 to ground. 1k5 pull-ups from "
              "3V3 to both op-amp inputs, hand-soldered 1 % thick film. A twisted pair soldered to the Rs1 pads for the meter. Every value "
              "here is the part's nominal; the stage 1 results carry the measured conversions.",
    ),
    "dev-v006-2A-E": Board(
        key="dev-v006-2A-E",
        label="osc-dev-v006 rev 2A, board E",
        uid="76e0bc220ef1abcd",
        shunt_mohm=60, shunt_tcr_ppm_per_c=50, gain_milli=14_884,
        vmotor_div_top=6_400, vmotor_div_bot=1_600,
        bias_top=430, bias_bot=100, bias_nom_counts=773,
        vbus_div_top=6_400, vbus_div_bot=1_600, rail_drop_mv=250,
        ntc_pullup_ohm=10_000, ntc_r25_ohm=10_000, ntc_beta=3950,
        opa_pullup_ohm=1_500,
        i_window_min_ticks=64, v_window_min_ticks=93,
        notes="The same parts as board D. 1k5 pull-ups from 3V3 to both op-amp inputs fitted by hand. "
              "Rest zero 1355 counts on the current channel against D's 1207, the pull-up and reference "
              "parts' tolerance on a zero that is the difference of two large terms. Other rework to confirm.",
    ),
    "dev-v006-3A-A": Board(
        key="dev-v006-3A-A",
        label="osc-dev-v006 rev 3A, board A",
        uid="cdab1cf75fbd4860",
        shunt_mohm=60, shunt_tcr_ppm_per_c=50, gain_milli=12_000,
        vmotor_div_top=6_800, vmotor_div_bot=1_500,
        bias_top=470, bias_bot=100, bias_nom_counts=719,
        vbus_div_top=6_800, vbus_div_bot=1_500, rail_drop_mv=250,
        ntc_pullup_ohm=10_000, ntc_r25_ohm=10_000, ntc_beta=3950,
        opa_pullup_ohm=3_300,
        i_window_min_ticks=64, v_window_min_ticks=93,
        # compiled firmware constants, not measurements: osc-servo-firmware
        # boards/osc-dev-v006/3A.toml, `i_settle_gain`, `bridge_min_ticks` and
        # `rail_source_mohm`, carried over from 2A until this board's stage 1
        i_settle_start_ticks=40,
        i_settle_q15=(37138, 35303, 34342, 33918, 33643, 33470, 33374, 33259,
                      33213, 33156, 33103, 33052, 33020, 32982, 32938, 32900,
                      32868, 32841, 32824, 32806, 32785),
        bridge_min_ticks=27,
        rail_source_mohm=800,
        notes="R414 60 mOhm, 1 %, 50 ppm per C, 1206, on Kelvin net-ties, with the bare op-amp at Rf 12K / Rg 1K. "
              "Terminal taps 6K8 over 1K5 returned to the VB node from 470 / 100. VSNS 6K8 / 1K5 to ground. "
              "3K3 pull-ups from 3V3 to both op-amp inputs. The gain quad, the pull-ups and the dividers are "
              "1 % 100 ppm thick film; the regulator is 1 %. DRV8837 bridge. Every value here is the part's "
              "nominal; the stage 1 results carry the measured conversions.",
    ),
}

# The board a capture script records to and a notebook reads: OSC_BOARD names
# a key of BOARDS, board D when unset.
DEFAULT = os.environ.get("OSC_BOARD", "dev-v006-2A-D")
if DEFAULT not in BOARDS:
    raise SystemExit(f"OSC_BOARD={DEFAULT!r} names no board; known: {', '.join(BOARDS)}")


def from_meta(meta):
    """The entry whose sense block a capture carries, None when no entry
    matches. Boards of one revision share a sense block, so a dataset names
    its board in its path and this is the check, not the selection."""
    for b in BOARDS.values():
        if all(meta.get("sense", {}).get(k) == v for k, v in b.sense.items()):
            return b
    return None
