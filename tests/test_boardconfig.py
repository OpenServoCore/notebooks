"""The board config words from a board's stage 1 results: board D's results
give the `[characterization]` words its firmware board config carries."""
import json
import shutil
import tomllib

import pytest

from oscnb import boardconfig, results

D = "dev-v006-2A-D"
# osc-servo-firmware boards/osc-dev-v006/2A.toml, [characterization]
D_WORDS = {"window_scale_q15": 32975, "terminal_offset_q4": 38, "brake_loop_mohm": 301,
           "crest_sample_ticks": 31, "shunt_on_lag_q4": 704, "tap_on_lag_q4": 632,
           "off_lag_q4": 224, "shunt_settle_q4": 1152}
# 2A.toml's [calibration] words stage 1 measures
D_CALIBRATION = {"i_window_min_ticks": 64, "v_window_min_ticks": 93, "bemf_window_min_ticks": 93,
                 "bridge_min_ticks": 27, "bias_brake_min_ticks": 960}
D_SETTLE = {"start_ticks": 40, "q15": [37138, 35303, 34342, 33918, 33643, 33470, 33374, 33259, 33213, 33156, 33103,
                                       33052, 33020, 32982, 32938, 32900, 32868, 32841, 32824, 32806, 32785]}
NEEDED = ("sample-timing", "terminal-chain", "bridge-states")


def _section(ws, section):
    return {w.name: w.value for w in ws if w.section == section}


def test_board_d_results_give_the_words_of_its_board_config():
    ws = boardconfig.words(D)
    assert _section(ws, boardconfig.CHAR) == D_WORDS
    calibration = _section(ws, boardconfig.CAL)
    # the hooked words, once D's results carry them
    assert calibration == {w: D_CALIBRATION[w] for w in calibration}
    assert _section(ws, boardconfig.SETTLE) in ({}, D_SETTLE)


def test_vdd_and_the_terminal_window_floors_are_not_printed():
    assert not {"vdd_mv", "v_window_min_ticks", "bemf_window_min_ticks"} & {w.name for w in boardconfig.words(D)}


def test_the_printed_block_parses_to_the_same_words_and_names_its_sources(capsys):
    assert boardconfig.main([D]) == 0
    text = capsys.readouterr().out
    doc = tomllib.loads(text)
    assert doc["characterization"] == D_WORDS and "vdd_mv" not in doc.get("calibration", {})
    for source in ("sample-timing results/dev-v006-2A-D.json window_scale, 1.006332",
                   "terminal_offset_counts, +2.382", "low_side_loop_ohm, 0.3008 ohm",
                   "shunt on 47 / 41, tap on 42 / 37, off 15 / 13, shunt settle 75 / 69"):
        assert source in " ".join(line.lstrip("# ") for line in text.splitlines())
    assert all(len(line) <= boardconfig.WIDTH and line.isascii() for line in text.splitlines())


def test_check_passes_a_matching_file_and_fails_on_a_difference(tmp_path, capsys):
    good = tmp_path / "good.toml"
    good.write_text("[board]\nname = \"x\"\n\n" + boardconfig.block(D, boardconfig.words(D)))
    assert boardconfig.main([D, "--check", str(good)]) == 0
    bad = tmp_path / "bad.toml"
    bad.write_text(good.read_text().replace("off_lag_q4 = 224", "off_lag_q4 = 225"))
    assert boardconfig.main([D, "--check", str(bad)]) == 1
    assert "off_lag_q4" in capsys.readouterr().out
    short = tmp_path / "short.toml"
    short.write_text(good.read_text().replace("crest_sample_ticks = 31\n", ""))
    assert boardconfig.compare(short, boardconfig.words(D)) == [("characterization.crest_sample_ticks", None, 31)]
    nominal = tmp_path / "nominal.toml"
    nominal.write_text("[calibration]\nvdd_mv = 3300\nrail_floor_mv = 3500\n\n" + good.read_text().split("\n\n", 1)[1])
    assert boardconfig.compare(nominal, boardconfig.words(D)) == []


def _root_with(tmp_path, experiments, key=D):
    for experiment in experiments:
        src = results.path("1-board", experiment, key)
        dst = boardconfig.result_path(tmp_path, experiment, key)
        dst.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(src, dst)
    return tmp_path


@pytest.mark.parametrize("missing", NEEDED)
def test_a_missing_result_names_the_experiment_to_run(tmp_path, capsys, missing):
    root = _root_with(tmp_path, [e for e in NEEDED if e != missing])
    assert boardconfig.main([D, "--root", str(root)]) == 1
    err = capsys.readouterr().err
    assert f"no {missing} result for {D}" in err
    assert f"stages/1-board/{missing}/capture.py" in err


def test_a_result_without_a_key_asks_for_its_notebook(tmp_path, capsys):
    root = _root_with(tmp_path, NEEDED)
    p = boardconfig.result_path(root, "sample-timing", D)
    doc = json.loads(p.read_text())
    del doc["crest_sample_ticks"]
    p.write_text(json.dumps(doc))
    assert boardconfig.main([D, "--root", str(root)]) == 1
    err = capsys.readouterr().err
    assert "has no crest_sample_ticks shunt" in err and "--only sample-timing" in err


def test_q_words_round_half_away_from_zero_and_stay_in_their_width():
    assert [boardconfig.q_round(x) for x in (2.5, -2.5, -25.84, 38.1)] == [3, -3, -26, 38]
    with pytest.raises(ValueError, match="terminal_offset_q4"):
        boardconfig._ranged("terminal_offset_q4", 40000, boardconfig.I16)


def test_each_hooked_word_is_printed_or_named_as_not_printed_yet():
    ws = boardconfig.words(D)
    printed = {w.path for w in ws}
    named = {line.split(":")[0] for line in boardconfig.pending(ws)}
    for path in [f"{boardconfig.CAL}.{word}" for word, *_ in boardconfig.HOOKED] + [boardconfig.SETTLE]:
        assert (path in named) != (path in printed or f"{path}.q15" in printed)


def test_the_hooks_fill_in_from_the_settle_gain_and_sample_timing_keys(tmp_path):
    root = _root_with(tmp_path, NEEDED)
    p = boardconfig.result_path(root, "sample-timing", D)
    doc = json.loads(p.read_text())
    doc["bridge_min_ticks"] = results.q(27, unit="ticks")
    p.write_text(json.dumps(doc))
    gain = boardconfig.result_path(root, "settle-gain", D)
    gain.parent.mkdir(parents=True)
    gain.write_text(json.dumps({"i_window_min_ticks": results.q(64, unit="ticks"),
                                "bias_brake_min_ticks": 960,
                                "settle_gain": {"start_ticks": 40, "q15": D_SETTLE["q15"]}}))
    ws = boardconfig.words(D, root)
    assert boardconfig.pending(ws) == []
    text = boardconfig.block(D, ws)
    doc = tomllib.loads(text)
    assert doc["calibration"]["i_settle_gain"] == D_SETTLE
    for word in ("i_window_min_ticks", "bridge_min_ticks", "bias_brake_min_ticks"):
        assert doc["calibration"][word] == D_CALIBRATION[word]
    board_toml = tmp_path / "2A.toml"
    board_toml.write_text(text.replace("[calibration]\n", "[calibration]\nvdd_mv = 3300\n"))
    assert boardconfig.compare(board_toml, ws) == []
