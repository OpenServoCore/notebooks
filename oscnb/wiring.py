"""Checks a capture script makes while the hands are still at the bench, so a
wiring fault stops the run before its dataset is recorded on it.

After each prompt that wires a load, `check_load` drives one short forward
rung at CHECK_DUTY_PCT and reads what the board's own shunt and taps saw:
the crest current over the rest zero against the current the volts across
the terminals and the load's resistance predict, through the board's
nominal conversions. On a resistor the crest sample reads the drive
window's current, V / R. On the RL dummy the current runs on through the
off phase under slow decay, so it reads about the duty times V / R. A
ratio outside FACTOR either way fails: an open joint reads next to no
current, a short or the wrong stage 0 load a third or three times of it.
Where a meter is in the loop or across the load, the same rung checks the
sign of its reading: red on MOT_A reads positive on a forward drive.
`check_meter_function` checks the dial before the pass.

A failed check prints what was read against what was expected and asks
again until the check passes; typing `skip` goes on and says so. Every
check's outcome is appended to `checks.csv` in the dataset folder.
"""
import csv
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from . import boards, results, tel

CHECK_DUTY_PCT = 25     # bridge-states' lower duty, above both window floors
CHECK_MS = 300
METER_MS = 2000         # a meter packet about every 0.51 s: three or four inside the rung
BASELINE_MS = 500
# Board D and rev 3A board A: 0.89 to 1.03 on every good wiring of stage 1's captures at 10 to 100 %, 3A's
# open joint 0.00 to 0.01, the series load read as the bare one 0.33.
FACTOR = 1.5
MIN_VOLTS = 1.0         # under this across the terminals the bridge did not drive
METER_FLOOR = {"DC A": 0.01, "DC V": 0.1}   # a reading under it is the meter at rest
FIX = {"DC A": "Turn the DMM's dial to DC A, the red lead in the A jack.",
       "DC V": "Turn the DMM's dial to DC V, the red lead in the V jack.",
       "C": "Turn the DMM's dial to temperature (C)."}


def load_ohm(name):
    """A stage 0 load's resistance, `bare` or `series`, ohms, from the
    power-resistors result."""
    return results.read("0-instruments", "power-resistors")[name]["r_cold"]["value"]


@dataclass(frozen=True)
class Reading:
    amps: float     # the crest shunt over the rest zero, the board's nominal scale
    volts: float    # the tap difference, the board's nominal divider


def reading(folder, board):
    """The forward rung of a check sweep as the board read it."""
    df, _ = tel.load(folder)
    zero = tel.baseline(df)["current_raw"].median()
    r = tel.rungs(df)
    if r.empty:
        raise RuntimeError(f"{folder}: the check recorded no driven rung")
    g = r.iloc[0]
    return Reading(amps=float(g["current_raw"] - zero) / board.counts_per_a,
                   volts=abs(float(g["vmotor_a"] - g["vmotor_b"])) * board.v_term_per_count)


def predicted_amps(reading, r_ohm, share=1.0):
    return share * reading.volts / r_ohm


def load_verdict(reading, r_ohm, share=1.0, factor=FACTOR):
    """(ok, text) of the current the board read against the one its volts
    and the load predict; `share` 1 on a resistor, the duty on the RL dummy."""
    if reading.volts < MIN_VOLTS:
        return False, (f"the taps read {reading.volts:.2f} V across the terminals, the bridge did not drive: "
                       "check the servo is awake on the bus and the rail is on")
    want = predicted_amps(reading, r_ohm, share)
    ratio = reading.amps / want
    seen = (f"{reading.amps * 1e3:.0f} mA at {reading.volts:.2f} V across the terminals, "
            f"{want * 1e3:.0f} mA predicted by the {r_ohm:.2f} ohm load")
    if share != 1.0:
        seen += f" at {share * 100:.0f} %"
    if ratio < 1 / factor:
        return False, (f"{seen}, ratio {ratio:.2f} under {1 / factor:.2f}: less current than the load "
                       "predicts, an open joint, a loose lead, the meter's fuse or a larger load")
    if ratio > factor:
        return False, (f"{seen}, ratio {ratio:.2f} over {factor:.2f}: more current than the load predicts, "
                       "a short across the load or a smaller load")
    return True, f"{seen}, ratio {ratio:.2f}, ok"


def meter_function_fix(seen, expect):
    """None when the meter is on `expect`, else the one line that fixes it."""
    if seen == expect:
        return None
    return f"The DMM is on {seen or 'nothing'}, this pass needs {expect}. {FIX.get(expect, '')}".rstrip()


def meter_sign_verdict(values, expect):
    """(ok, text) of the meter's readings over a forward drive: red on
    MOT_A reads positive."""
    floor = METER_FLOOR[expect]
    unit = "A" if expect == "DC A" else "V"
    v = np.asarray([x for x in values if x is not None and np.isfinite(x)], float)
    driven = v[np.abs(v) >= floor]
    if len(driven) == 0:
        return False, (f"the DMM read nothing over {floor:g} {unit} during the forward drive: check its leads "
                       "are on the load and in the right jacks")
    m = float(np.median(driven))
    if m < 0:
        return False, (f"the DMM reads {m:+.3f} {unit} on a forward drive: swap its two leads, "
                       "the red one to MOT_A")
    return True, f"the DMM reads {m:+.3f} {unit} on a forward drive, ok"


def drive(board, meter=None, ms=CHECK_MS, folder=None):
    """One forward rung at CHECK_DUTY_PCT under the laps' current limit,
    recorded to `folder`, a scratch folder dropped after when None:
    (Reading, the meter's values during it)."""
    from . import laps, osc     # the bench stack stays out of the decision logic's import
    seen = []
    if meter is not None:
        meter.on_packet = lambda row: seen.append(row[2])
    try:
        with tempfile.TemporaryDirectory() as tmp, osc.Limit(laps.LIMIT_COUNTS):
            folder = Path(tmp) / "check" if folder is None else Path(folder)
            osc.sweep(folder, [f"{CHECK_DUTY_PCT}@{ms}"], baseline_ms=BASELINE_MS, rest_ms=200, dirs="fwd",
                      tel_chunks=osc.CHUNKS_RAW)
            got = reading(folder, board)
    finally:
        if meter is not None:
            meter.on_packet = None
    return got, seen


def record(out, row):
    """Append one check's outcome to `checks.csv` in `out`."""
    if out is None:
        return
    path = Path(out) / "checks.csv"
    new = not path.exists()
    with open(path, "a", newline="") as f:
        w = csv.writer(f, lineterminator="\n")
        if new:
            w.writerow(["t_host", "check", "outcome", "amps", "volts", "predicted_amps", "meter"])
        w.writerow([f"{time.time():.3f}", *row])


def check_load(label, r_ohm, board=None, inductive=False, meter=None, expect=None, out=None,
               ask=input, run=drive, log=print):
    """Drive the check rung until the load carries the current it predicts
    and, with `meter` on `expect`, the meter reads it with the right sign.
    Returns the last Reading."""
    board = board or boards.BOARDS[boards.DEFAULT]
    share = CHECK_DUTY_PCT / 100 if inductive else 1.0
    while True:
        got, values = run(board, meter, METER_MS if meter is not None else CHECK_MS)
        verdicts = [load_verdict(got, r_ohm, share)]
        if meter is not None:
            verdicts.append(meter_sign_verdict(values, expect))
        for ok, text in verdicts:
            log(f"{label}: {text}")
        ok = all(v for v, _ in verdicts)
        shown = [x for x in values if x is not None]
        row = [label, "", f"{got.amps:.4f}", f"{got.volts:.3f}", f"{predicted_amps(got, r_ohm, share):.4f}",
               f"{np.median(shown):.4f}" if meter is not None and shown else ""]
        if ok:
            row[1] = "pass"
            record(out, row)
            return got
        answer = ask(f"{label}: the check failed. Fix it and press Enter to check again, "
                     "or type skip to go on without it. ")
        if answer.strip().lower() == "skip":
            log(f"{label}: going on with a failed check")
            row[1] = "skipped"
            record(out, row)
            return got
        row[1] = "fail"
        record(out, row)


def check_meter_function(meter, expect, ask=input):
    """Ask until the meter's dial is on `expect`."""
    while True:
        row = meter.fresh()
        fix = meter_function_fix(None if row is None else row[1], expect)
        if fix is None:
            return
        ask(f"{fix} Enter when done. ")
