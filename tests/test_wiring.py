"""The bench checks of the stage 1 capture scripts, their decisions without
hardware: the load's current against its prediction, the meter's dial and
the sign of its reading, and the ask-again loop around them."""
import csv

import pytest

from oscnb import boards, results, tel, wiring
import sweep_synth as synth

D = boards.BOARDS["dev-v006-2A-D"]
BARE = 5.09


def test_the_stage_0_loads_read_from_the_committed_power_resistors_result():
    # the real file, so the result's shape (`r_cold` under each load) is what is read
    assert wiring.load_ohm("bare") == pytest.approx(5.092, abs=0.001)
    assert wiring.load_ohm("series") == pytest.approx(15.27, abs=0.01)


def test_a_resistor_that_carries_its_current_passes():
    ok, text = wiring.load_verdict(wiring.Reading(amps=0.65, volts=3.3), BARE)
    assert ok and "ratio 1.00" in text


def test_an_open_joint_fails_with_what_was_read_and_what_was_expected():
    # rev 3A board A's `ra` wiring: 2 mA at 4.99 V on the RL dummy at 25 %
    ok, text = wiring.load_verdict(wiring.Reading(amps=0.002, volts=4.99), BARE, share=0.25)
    assert not ok
    assert "2 mA at 4.99 V" in text and "245 mA predicted" in text and "open joint" in text


def test_the_wrong_load_fails_either_way():
    on_series = wiring.Reading(amps=3.3 / 15.27, volts=3.3)
    assert not wiring.load_verdict(on_series, BARE)[0]
    assert wiring.load_verdict(on_series, 15.27)[0]
    ok, text = wiring.load_verdict(wiring.Reading(amps=3.3 / BARE, volts=3.3), 15.27)
    assert not ok and "short" in text


def test_the_factor_bounds_pass_and_just_past_them_fail():
    want = 3.3 / BARE
    for ratio, ok in ((1 / wiring.FACTOR * 1.001, True), (wiring.FACTOR * 0.999, True),
                      (1 / wiring.FACTOR * 0.99, False), (wiring.FACTOR * 1.01, False)):
        assert wiring.load_verdict(wiring.Reading(amps=want * ratio, volts=3.3), BARE)[0] is ok


def test_no_volts_across_the_terminals_fails_as_no_drive():
    ok, text = wiring.load_verdict(wiring.Reading(amps=0.0, volts=0.05), BARE)
    assert not ok and "did not drive" in text


def test_an_rl_load_is_predicted_at_the_duty():
    # board D's `ra` sweep at 25 %: 223 mA at 4.83 V
    assert wiring.load_verdict(wiring.Reading(amps=0.2227, volts=4.83), BARE, share=0.25)[0]
    assert not wiring.load_verdict(wiring.Reading(amps=0.2227, volts=4.83), BARE)[0]


@pytest.mark.parametrize("wiring_name", ["r", "ra", "rab", "rb"])
def test_board_d_bridge_states_wirings_pass_at_the_check_duty(wiring_name):
    # a real osc-lab recording through the check's own reader: its first rung is 25 % forward, as the check's is
    folder = results.ROOT / "telemetry" / D.key / "bridge-states" / "capture-1" / wiring_name / "sweep-slow"
    first = tel.rungs(tel.load(folder)[0]).iloc[0]
    assert (first["dir"], round(first["duty_ticks"] * 100 / D.pwm_arr)) == (1, wiring.CHECK_DUTY_PCT)
    share = 1.0 if wiring_name == "r" else wiring.CHECK_DUTY_PCT / 100
    assert wiring.load_verdict(wiring.reading(folder, D), wiring.load_ohm("bare"), share)[0]


def test_reading_takes_the_forward_rung_through_the_nominal_conversions(tmp_path):
    synth.write(tmp_path, board=D, rungs=((32767, 1),), rail_v=3.7, r_load=BARE)
    got = wiring.reading(tmp_path, D)
    assert got.amps == pytest.approx(3.7 / BARE, rel=0.02)
    assert wiring.load_verdict(got, BARE)[0]


def test_the_meter_function_check_names_the_fix():
    assert wiring.meter_function_fix("DC A", "DC A") is None
    line = wiring.meter_function_fix("DC V", "DC A")
    assert "on DC V" in line and "needs DC A" in line and "A jack" in line and "\n" not in line
    assert "on nothing" in wiring.meter_function_fix(None, "DC V")


def test_the_meter_sign_on_a_forward_drive():
    assert wiring.meter_sign_verdict([0.0, 0.17, 0.18, 0.18, 0.0], "DC A")[0]
    ok, text = wiring.meter_sign_verdict([0.0, -0.9, -0.91, None, float("nan")], "DC V")
    assert not ok and "swap" in text and "MOT_A" in text
    ok, text = wiring.meter_sign_verdict([0.0, 0.002, -0.001], "DC A")
    assert not ok and "read nothing" in text


class FakeMeter:
    def __init__(self, functions):
        self.functions = list(functions)
        self.on_packet = None

    def fresh(self):
        return (0.0, self.functions.pop(0), 0.0, "")


def test_the_dial_is_asked_for_until_it_is_right():
    asked = []
    wiring.check_meter_function(FakeMeter(["DC V", "ohm", "DC A"]), "DC A", ask=asked.append)
    assert len(asked) == 2 and all("needs DC A" in a for a in asked)


def _runs(*results):
    queue = list(results)
    calls = []

    def run(board, meter, ms):
        calls.append(ms)
        return queue.pop(0)
    return run, calls


def test_a_failed_check_asks_again_until_it_passes_and_records_each(tmp_path):
    run, calls = _runs((wiring.Reading(0.002, 3.7), []), (wiring.Reading(0.72, 3.7), []))
    asked = []
    got = wiring.check_load("bare load", BARE, board=D, out=tmp_path, ask=lambda t: asked.append(t) or "",
                            run=run, log=lambda t: None)
    assert got.amps == 0.72 and len(asked) == 1 and calls == [wiring.CHECK_MS] * 2
    rows = list(csv.DictReader(open(tmp_path / "checks.csv")))
    assert [r["outcome"] for r in rows] == ["fail", "pass"]


def test_a_reversed_meter_fails_the_check_and_skip_goes_on_recorded(tmp_path):
    run, calls = _runs((wiring.Reading(0.72, 3.7), [0.0, -0.18, -0.18]))
    printed = []
    wiring.check_load("bare load", BARE, board=D, meter=FakeMeter([]), expect="DC A", out=tmp_path,
                      ask=lambda t: "skip", run=run, log=printed.append)
    assert calls == [wiring.METER_MS]
    assert any("swap" in p for p in printed) and any("failed check" in p for p in printed)
    rows = list(csv.DictReader(open(tmp_path / "checks.csv")))
    assert [r["outcome"] for r in rows] == ["skipped"] and float(rows[0]["meter"]) == pytest.approx(-0.18)
