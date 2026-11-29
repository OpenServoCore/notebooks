"""The position table in the format of protocol sec 5.7, offline: the
interpolation on hand-computed points, the hold band's gain, the
servo's two rules, the build from a small synthetic lookup, the
held-out grade through it, the board's wide-code step ahead of the
table in every grade, the install plan's wire steps and the install
itself on a fake window, and the table read back off it."""
import hashlib
import json

import numpy as np
import pandas as pd
import pytest

from oscnb import position as pe
from oscnb import postable as pt
from oscnb import results
from oscnb import widecodes as wc

PAIR = "synth__board"
STOPS = (82, 3792)
# where the fake servo's descriptor places the window and its points
AT = {pt.WINDOW: (0x19c, 1, b"\x00"), pt.POINTS: (0x19e, 64, bytes(64))}


def table(**points):
    k = np.zeros(pt.INTERVALS, np.int64)
    for i, c in points.items():
        k[int(i[1:])] = c
    return k


def step(rise):
    """A rise at point 101 tapering back to zero 15 counts a point, so only
    the rise's interval is off nominal."""
    k = np.zeros(pt.INTERVALS, np.int64)
    c, i = rise, 101
    while c > 0:
        k[i] = c
        c -= pt.GRID - 1
        i += 1
    return k


def test_identity_is_raw_shifted_by_four():
    raw = np.arange(4096)
    np.testing.assert_array_equal(pt.interp_q4(raw, np.zeros(256, int)), raw << 4)


def test_interpolation_at_hand_computed_points():
    k = table(k100=5, k101=-3)
    for raw, want in ((1599, 1599 * 16 + 5 * 15), (1600, 1605 * 16),
                      (1608, 1613 * 16 - 8 * 8), (1615, 1620 * 16 - 8 * 15),
                      (1616, 1613 * 16), (1624, 1621 * 16 + 3 * 8)):
        assert pt.interp_q4(raw, k) == want, raw


def test_the_band_gain_is_the_intervals_clamped_as_the_servo_clamps_it():
    # intervals 99 to 102: Q4 gains 21, 8, 81 and 1
    t = pt.Table(table(k100=5, k101=-3, k102=62, k103=47), *STOPS, -90.0, 90.0)
    assert t.band_gain(16 * np.arange(99, 103) + 7).tolist() == [21 / 16, 0.5, 4.0, 0.5]
    assert t.band_gain(1599) == 21 / 16 and t.band_gain(1600) == 0.5
    assert t.band_gain(2000) == 1.0


def test_interpolation_wraps_like_a_u16_and_masks_to_12_bits():
    assert pt.interp_q4(0, table(k0=-1)) == 0xFFF0
    assert pt.interp_q4(4095, table(k255=1)) == (4096 << 4) - 15
    k = table(k100=5)
    assert pt.interp_q4(0x1640, k) == pt.interp_q4(0x640, k)


def test_ends_rule_with_the_stops_off_and_on_a_point():
    for i in (13, 14, 240, 255):
        assert pt.validate(table(**{f"k{i}": 1}), 209, 3849).startswith("REJECT_ENDS")
    for i in (15, 239):
        assert pt.validate(table(**{f"k{i}": 1}), 209, 3849) is None
    for i in (15, 16, 240):
        assert pt.validate(table(**{f"k{i}": 1}), 256, 3840).startswith("REJECT_ENDS")
    for i in (17, 239):
        assert pt.validate(table(**{f"k{i}": 1}), 256, 3840) is None
    assert pt.validate(np.zeros(256, int), 0, 0) is None
    assert pt.validate(table(k100=1), 0, 0).startswith("REJECT_ENDS")


def test_shape_rule_and_ends_judged_first():
    assert "intervals 100" in pt.validate(table(k100=16), 209, 3849)
    assert pt.validate(table(k100=15), 209, 3849) is None
    assert pt.validate(step(240), 209, 3849).startswith("REJECT_SHAPE")
    assert pt.validate(step(239), 209, 3849) is None
    assert pt.validate(table(k0=-100), 209, 3849).startswith("REJECT_ENDS")


def angle_at(counts):
    """A monotone pot read backwards: about 20 counts/deg with a bend."""
    c = np.asarray(counts, float)
    return -180 + (c - 100) / 20.0 + 1.5 * np.sin(c / 300)


def write_lookup(root, pitch=32, first=384, last=3488, angle=angle_at):
    knots = np.arange(first, last + 1, pitch, dtype=float)
    a = angle(knots)
    folder = root / "stages" / "4-estimators" / "position" / "results"
    folder.mkdir(parents=True)
    pd.DataFrame({"counts": knots.astype(int), "angle_deg": a}).to_csv(
        folder / f"{PAIR}.lookup.csv", index=False)
    q = results.quantity
    doc = {"lookup_pitch_counts": q(pitch), "lookup_knot_first_counts": q(first),
           "lookup_knot_last_counts": q(last),
           "lookup_entries_guard_to_guard": q(len(knots)),
           "end_line_low_counts_per_deg": q((knots[1] - knots[0]) / (a[1] - a[0])),
           "end_line_high_counts_per_deg": q((knots[-1] - knots[-2]) / (a[-1] - a[-2])),
           "table_term_heldout_deg_rms": q(0.16),
           "table_term_heldout_counts_rms": q(3.4),
           "heldout_lead_applied_deg_rms": q(0.41)}
    (folder / f"{PAIR}.json").write_text(json.dumps(doc))


@pytest.fixture
def repo(tmp_path, monkeypatch):
    monkeypatch.setattr(results, "ROOT", tmp_path)
    monkeypatch.setattr(pt, "OUT_DIR", tmp_path / "stages" / "5-closed-loop" / "calibration")
    return tmp_path


def test_build_linearizes_the_lookup_with_the_stops_fixed(repo):
    write_lookup(repo)
    t, path = pt.build(PAIR, *STOPS)
    assert path == repo / "stages" / "5-closed-loop" / "calibration" / f"{PAIR}.pos_lut.json"
    assert pt.validate(t.points, *STOPS) is None
    assert pt.interp_q4(STOPS[0], t.points) == STOPS[0] << 4
    assert pt.interp_q4(STOPS[1], t.points) == STOPS[1] << 4
    raw = np.arange(4096)
    np.testing.assert_array_equal(t.lin(raw) * 16, pt.interp_q4(raw, t.points))
    lk, _, _ = pt.lookup_of_record(PAIR)
    inside = np.arange(384, 3489)
    err_counts = (t.angle(inside) - lk.angle(inside)) * t.scale
    assert np.abs(err_counts).max() <= 0.5 + 1e-9
    np.testing.assert_allclose(t.counts(lk.angle(inside)), inside, atol=0.6)
    doc = json.loads(path.read_text())
    assert doc["inputs"]["lookup"] == f"stages/4-estimators/position/results/{PAIR}.lookup.csv"
    assert doc["inputs"]["stops"]["raw_min"] == STOPS[0]
    assert len(doc["points_by_page"]) == 8 and all(len(p) == 32 for p in doc["points_by_page"])
    assert "/" + "Users" not in path.read_text() and "/" + "home" not in path.read_text()
    back, _ = pt.load(PAIR)
    np.testing.assert_array_equal(back.points, t.points)


def fitted(repo, slots, read=True):
    """Stage 4's lookup of record as a fit on the board's wide-code
    result leaves it: the result of `slots` at its place, and stage 4's
    result naming it among the results it read, when `read`. Returns
    the wide-code result's path."""
    write_lookup(repo)
    wide = wc.result_file("board")
    wide.parent.mkdir(parents=True)
    wide.write_text(json.dumps({wc.FIELD: list(slots)}))
    res = results.path(*pt.STAGE4, pair=PAIR)
    doc = json.loads(res.read_text())
    doc["inputs"] = {"stages/1-board/current-scale/results/board.json": "0" * 40}
    if read:
        doc["inputs"][results.rel(wide).as_posix()] = hashlib.sha1(wide.read_bytes()).hexdigest()
    res.write_text(json.dumps(doc))
    return wide


def built_doc(repo):
    _, path = pt.build(PAIR, *STOPS)
    return json.loads(path.read_text())


SLOTS = bytes([0, 0, 0, 88] + [0] * 12)


def test_build_names_the_slots_the_lookup_was_fitted_on(repo):
    fitted(repo, SLOTS)
    doc = built_doc(repo)
    assert doc["inputs"]["fitted_on_slots_sha1"] == hashlib.sha1(SLOTS).hexdigest() == pt.slots_sha1(list(SLOTS))
    assert pt.fitted_on_said(doc) == f"lookup fitted on wide-code slots of sha1 {hashlib.sha1(SLOTS).hexdigest()}"


def test_build_says_when_the_fit_recorded_no_slots(repo):
    # a stage 4 result written before results named what they read
    write_lookup(repo)
    doc = built_doc(repo)
    assert "fitted_on_slots_sha1" in doc["inputs"] and doc["inputs"]["fitted_on_slots_sha1"] is None
    assert pt.fitted_on_said(doc) == "the wide-code slots its lookup was fitted on are not recorded"


def test_build_says_when_the_fit_read_no_wide_code_result(repo):
    fitted(repo, SLOTS, read=False)
    assert built_doc(repo)["inputs"]["fitted_on_slots_sha1"] is None
    # and a table file written before the key reads as not recorded too
    doc = built_doc(repo)
    del doc["inputs"]["fitted_on_slots_sha1"]
    assert pt.fitted_on_said(doc) == "the wide-code slots its lookup was fitted on are not recorded"


def test_build_refuses_a_lookup_fitted_on_a_wide_code_result_that_moved(repo):
    wide = fitted(repo, SLOTS)
    then = hashlib.sha1(wide.read_bytes()).hexdigest()
    wide.write_text(json.dumps({wc.FIELD: [0, 0, 0, 48] + [0] * 12}))
    with pytest.raises(ValueError) as e:
        pt.build(PAIR, *STOPS)
    assert str(e.value) == (f"stages/1-board/wide-codes/results/board.json is no longer the wide-code result the "
                            f"lookup was fitted on (sha1 {then} then, {hashlib.sha1(wide.read_bytes()).hexdigest()} "
                            f"now): re-run stage 4 position, then `postable build`")
    assert not pt.out_path(PAIR).exists()
    wide.unlink()
    with pytest.raises(ValueError, match="then, gone now"):
        pt.build(PAIR, *STOPS)


def test_build_refuses_a_lookup_off_the_grid_or_out_of_step_with_its_result(repo):
    write_lookup(repo, pitch=24, first=384, last=3480)
    with pytest.raises(ValueError, match="grid"):
        pt.build(PAIR, *STOPS)
    folder = repo / "stages" / "4-estimators" / "position" / "results"
    for f in folder.iterdir():
        f.unlink()
    folder.rmdir()
    write_lookup(repo)
    doc = json.loads((folder / f"{PAIR}.json").read_text())
    doc["lookup_knot_first_counts"]["value"] = 416
    (folder / f"{PAIR}.json").write_text(json.dumps(doc))
    with pytest.raises(ValueError, match="lookup_knot_first_counts"):
        pt.build(PAIR, *STOPS)


def test_build_refuses_a_table_the_servo_would_reject(repo):
    def flat_cell(c):
        """A cell that barely turns: a near-zero local gain."""
        c = np.asarray(c, float)
        return angle_at(np.where(c <= 1984, c, np.where(
            c >= 2048, c - 63.936, 1984 + (c - 1984) * 0.001)))
    write_lookup(repo, angle=flat_cell)
    with pytest.raises(ValueError, match="REJECT_SHAPE"):
        pt.build(PAIR, *STOPS)
    assert not pt.out_path(PAIR).exists()
    with pytest.raises(ValueError, match="stops"):
        pt.from_lookup(pe.Lookup("counts", [384, 416, 448], [0, 1, 2]), 3792, 82)


def test_load_refuses_a_hand_edited_table(repo):
    write_lookup(repo)
    _, path = pt.build(PAIR, *STOPS)
    doc = json.loads(path.read_text())
    doc["points_by_page"][0][2] = 4
    path.write_text(json.dumps(doc))
    with pytest.raises(ValueError, match="REJECT_ENDS: points 2 "):
        pt.load(PAIR)


def test_plan_writes_every_page_then_commits_and_reads_back_and_does_not_save(repo, monkeypatch):
    monkeypatch.setattr(pt.osc, "field", AT.get)
    write_lookup(repo)
    t, _ = pt.build(PAIR, *STOPS)
    text = pt.plan(PAIR)
    cmds = [ln for ln in text.splitlines() if not ln.startswith("#")]
    stores = [c.split()[5] for c in cmds if " write 0x19c " in c and len(c.split()[5]) == 132]
    assert len(stores) == 8
    for p, hexed in enumerate(stores):
        b = bytes.fromhex(hexed)
        assert b[0] == p and b[1] == pt.STORE
        np.testing.assert_array_equal(np.frombuffer(b[2:], "<i2"), t.points[32 * p:32 * (p + 1)])
    order = [next(i for i, c in enumerate(cmds) if key in c)
             for key in ("get torque_enable", "write 0x19c 0001", "write 0x19c 0003",
                         "write 0x19c 0702")]
    assert order == sorted(order)
    # the SAVE is the constant set's alone: the plan has no step that saves
    words = {c.split()[3] for c in cmds}
    assert words <= {"get", "write"}
    assert "oscnb.constants install" in text


def synthetic_sets(seed=2):
    """Moving frames, rest points and scored frames in two folds over a
    pot that reads angle_at backwards, each segment with its own offset."""
    rng = np.random.default_rng(seed)
    counts = np.linspace(600, 3200, 3000)
    theta = angle_at(counts)
    moving, rest, scored = [], [], []
    for s in range(8):
        sl = slice(s * 300, s * 300 + 1200)
        off = rng.normal(0, 0.2)
        f = pd.DataFrame({"sid": f"s{s}", "fold": s % 2, "pos": counts[sl],
                          "image_deg": theta[sl] + off + rng.normal(0, 0.05, len(counts[sl]))})
        moving.append(f)
        scored.append(f.assign(pos_cam=f["pos"]))
    for q in (0, 1):
        c = np.linspace(700 + 50 * q, 3100, 20)
        rest.append(pd.DataFrame({"fold": q, "pos": c, "image_deg": angle_at(c)}))
    return (pd.concat(moving, ignore_index=True), pd.concat(rest, ignore_index=True),
            pd.concat(scored, ignore_index=True))


def test_heldout_through_the_table_matches_the_lookup():
    moving, rest, scored = synthetic_sets()
    g = pt.heldout(moving, rest, scored, *STOPS, 32)
    assert g["lookup"][0] < 0.06
    assert abs(g["table"][0] - g["lookup"][0]) < 0.005
    assert abs(g["table"][2] - g["lookup"][2]) < 0.005
    assert g["lookup"][2] > g["lookup"][0]


def test_heldout_on_the_synthetic_set_grades_as_before_the_step():
    """The sets carry no wide code, the case of an all-zero map: the grade
    is the one the function gave before the readings carried the step."""
    g = pt.heldout(*synthetic_sets(), *STOPS, 32)
    assert g["lookup"] == pytest.approx((0.05608246882328809, 1.166487788285159,
                                         0.16173837401104388, 3.1939896694756533), rel=1e-9)
    assert g["table"] == pytest.approx((0.056972532273649824, 1.1806920953057745,
                                        0.16283969303151805, 3.2136365183210294), rel=1e-9)


def test_format_cost_under_an_all_zero_map_is_the_cost_on_raw_codes(repo):
    write_lookup(repo)
    t, _ = pt.build(PAIR, *STOPS)
    lk, _, _ = pt.lookup_of_record(PAIR)
    # what the function gave on raw codes, before it took the slots
    assert pt.format_cost(t, lk, bytes(wc.SLOTS)) == pytest.approx(
        [0.012050673362341623, 0.02472723382565789, 0.242929806271126, 0.4984768852552037,
         0.011697402050989271, 0.02472723382565789, 0.2358082016397897, 0.4984768852552037],
        rel=1e-9)


def tent():
    """A table 8 counts up at raw 1024 and a pot on its line, 20 counts/deg:
    the interval under 1024 gains 1.5, the one over it 0.5, and the table
    reads tent-shaped off the pot, 0 at 1008 and 1040, in counts."""
    t = pt.Table(table(k64=8), *STOPS, -180.0, 5.5)
    assert t.scale == 20.0
    line = pe.Lookup("counts", [384, 3488], [-164.9, -9.7])
    return t, line


def test_a_wide_code_is_graded_through_the_table_at_the_compensated_raw():
    t, line = tent()
    slots = bytearray(wc.SLOTS)
    slots[1023 >> 8] = 80               # 1023 stands for 1028
    # 4 counts into the interval over 1024, gain 0.5
    assert t.lin(1023 + 80 / 16) == 1028 + 8 - 8 * 4 / 16 == 1034.0
    assert t.lin(1023) == 1023 + 7.5
    # squared counts off the pot's line over every code of the tent
    raw = 2 * sum((j / 2) ** 2 for j in range(16)) + 8 ** 2
    stepped = raw - 7.5 ** 2 + (float(t.lin(1023 + 80 / 16)) - (1023 + 80 / 16)) ** 2
    for first, n in ((0, 3488 - 384 + 1), (4, STOPS[1] - STOPS[0] + 1)):
        zero = pt.format_cost(t, line, bytes(wc.SLOTS))[first:first + 4]
        assert zero == pytest.approx([(raw / n) ** 0.5 / 20, 8 / 20, (raw / n) ** 0.5, 8])
        got = pt.format_cost(t, line, bytes(slots))[first:first + 4]
        assert got == pytest.approx([(stepped / n) ** 0.5 / 20, 8 / 20, (stepped / n) ** 0.5, 8])
    assert stepped == 684 - 56.25 + 36


def test_the_sitting_is_loaded_with_the_boards_step_and_names_its_slots(repo, monkeypatch):
    from oscnb import potframes
    meta = {"sense": "the board's"}
    seen = []

    class Frames:
        sweeps = {("pass-1", 0): (None, meta, None)}

    def load(pair_dir, manifest=None, wide_codes=False):
        seen.append((pair_dir, wide_codes))
        return Frames()

    monkeypatch.setattr(potframes, "load", load)
    monkeypatch.setattr(pt.widecodes, "slots_of_meta", lambda m: ("the slots of", m))
    pf, slots = pt.sitting(PAIR)
    assert seen == [(repo / "telemetry" / PAIR, True)]
    assert isinstance(pf, Frames) and slots == ("the slots of", meta)


def test_frames_loaded_on_raw_codes_are_refused():
    class Raw:
        chains = pd.DataFrame({"clip": ["pass-1"], "k": [0]})
        frames = pd.DataFrame({"clip": ["pass-1"], "k": [0], "seg": [1], "host": [0.0],
                               "image_deg": [0.0]})

        def rows(self, clip, k):
            return pd.DataFrame({"seg": [1], "host": [0.0], "pos": [1000]}), {}, None

    with pytest.raises(ValueError, match="pass-1/0: its rows carry the raw pot code"):
        pt.stage4_sets(Raw())


class FakeWindow:
    """The table's paged window: a STORE lands its page in a dict, a COMMIT
    lands `verdict` (LOADING for one that never lands), a FETCH copies a
    page back with `flip` xor-ed into its first byte on page `bad`."""

    def __init__(self, stops, torque="off", verdict="LIVE", bad=None, flip=0):
        self.regs = {"torque_enable": torque, "raw_min": stops[0], "raw_max": stops[1],
                     "pos_lut_page": 0, "pos_lut_state": pt.STATES.index("IDENTITY")}
        self.verdict, self.bad, self.flip = verdict, bad, flip
        self.pages, self.window, self.log = {}, bytes(64), []

    def get(self, field):
        self.log.append(("get", field))
        return self.regs[field]

    def field(self, name):
        self.log.append(("field", name))
        return AT.get(name)

    def write(self, addr, data):
        self.log.append(("write", data.hex()))
        assert addr == AT[pt.WINDOW][0]
        page, cmd = data[0], data[1]
        if len(data) > 2:
            self.window = bytes(data[2:])
        if cmd == pt.STORE:
            self.pages[page] = self.window
            self.regs["pos_lut_state"] = pt.STATES.index("LOADING")
        elif cmd == pt.COMMIT:
            self.regs["pos_lut_state"] = pt.STATES.index(self.verdict)
        elif cmd == pt.FETCH:
            w = bytearray(self.pages[page])
            if page == self.bad:
                w[0] ^= self.flip
            self.window = bytes(w)

    def read(self, addr, n):
        self.log.append(("read", addr, n))
        assert addr == AT[pt.POINTS][0] and n == len(self.window)
        return self.window

    def writes(self):
        return [c for c in self.log if c[0] == "write"]


@pytest.fixture
def window(repo, monkeypatch):
    write_lookup(repo)
    t, _ = pt.build(PAIR, *STOPS)

    def make(**kw):
        stops = kw.pop("stops", STOPS)
        w = FakeWindow(stops, **kw)
        for name in ("get", "field", "write", "read"):
            monkeypatch.setattr(pt.osc, name, getattr(w, name))
        monkeypatch.setattr(pt.time, "sleep", lambda s: None)
        return w
    make.table = t
    return make


def test_install_stores_commits_and_reads_every_page_back(window):
    w = window()
    t = pt.install(PAIR)
    assert w.regs["pos_lut_state"] == pt.STATES.index("LIVE")
    for p in range(pt.PAGES):
        np.testing.assert_array_equal(np.frombuffer(w.pages[p], "<i2"), t.points[32 * p:32 * (p + 1)])
    assert w.log[:2] == [("field", pt.WINDOW), ("field", pt.POINTS)]
    assert [c[1] for c in w.log[2:7]] == ["torque_enable", "raw_min", "raw_max", "pos_lut_page",
                                          "pos_lut_state"]
    assert sum(c[0] == "read" for c in w.log) == pt.PAGES
    # the writes are the plan's, in its order
    planned = [c.split()[5] for c in pt.plan(PAIR).splitlines()
               if not c.startswith("#") and c.split()[3] == "write"]
    assert [h for _, h in w.writes()] == planned
    assert not any(c[0] == "run" for c in w.log)


@pytest.mark.parametrize("kw, match", [
    ({"torque": "on"}, "torque_enable reads on"),
    ({"stops": (STOPS[0] + 16, STOPS[1])}, f"raw_min reads {STOPS[0] + 16}, the install wants {STOPS[0]}"),
    ({"stops": (STOPS[0], STOPS[1] - 1)}, f"raw_max reads {STOPS[1] - 1}"),
])
def test_install_refuses_before_anything_is_written(window, kw, match):
    w = window(**kw)
    with pytest.raises(pt.settings.Refused, match=match):
        pt.install(PAIR)
    assert w.writes() == [] and w.pages == {}


def test_a_table_is_read_from_the_points_the_servo_holds():
    data = b"".join(pt.page_bytes(step(40), p) for p in range(pt.PAGES))
    back = pt.from_points(data, *STOPS)
    assert np.array_equal(back.points, step(40)) and (back.raw_min, back.raw_max) == STOPS
    # against a stop past the rise the servo would refuse the same points, and so does this
    with pytest.raises(ValueError, match="the servo would refuse these points: REJECT_ENDS: points 101, 102 "):
        pt.from_points(data, 102 * pt.GRID, STOPS[1])


def test_install_refuses_a_state_it_cannot_name(window):
    w = window()
    w.regs["pos_lut_state"] = 9
    with pytest.raises(pt.settings.Refused, match="pos_lut_state reads 9"):
        pt.install(PAIR)
    assert w.writes() == []


@pytest.mark.parametrize("verdict, match", [
    ("REJECT_ENDS", "the COMMIT landed REJECT_ENDS"),
    ("REJECT_SHAPE", "the COMMIT landed REJECT_SHAPE"),
    ("LOADING", "still LOADING 1 s after the COMMIT"),
])
def test_install_raises_a_commit_that_does_not_land_live_by_name(window, verdict, match):
    w = window(verdict=verdict)
    with pytest.raises(pt.settings.Refused, match=match):
        pt.install(PAIR)
    assert not any(c[0] == "read" for c in w.log)


def test_an_all_zero_table_is_to_land_identity(window):
    zero = pt.from_points(bytes(2 * pt.INTERVALS), *STOPS)
    poll = [x for x in pt.install_steps(zero, AT[pt.WINDOW][0]) if not isinstance(x, str) and x.op == "poll"]
    assert [(x.field, x.want) for x in poll] == [("pos_lut_state", "IDENTITY")]
    w = window(verdict="IDENTITY")
    pt.install_table(zero)
    assert len(w.writes()) == 2 * pt.PAGES + 1 and sum(c[0] == "read" for c in w.log) == pt.PAGES
    # a firmware that judges only the shape lands it LIVE, which is said as that
    w = window(verdict="LIVE")
    with pytest.raises(pt.settings.Refused, match="the COMMIT of an all-zero table landed LIVE, not IDENTITY: the "
                                                  "servo's firmware lands an all-zero table LIVE"):
        pt.install_table(zero)
    assert not any(c[0] == "read" for c in w.log)


def test_install_raises_a_read_back_that_differs_with_its_page(window):
    w = window(bad=5, flip=0x01)
    with pytest.raises(pt.settings.Refused, match="page 5 reads back"):
        pt.install(PAIR)
    assert sum(c[0] == "read" for c in w.log) == 6


def test_the_table_reads_back_off_the_servo_with_its_state_by_fetches_alone(window):
    w = window()
    t = pt.install(PAIR)
    w.log.clear()
    state, points = pt.on_servo()
    assert state == "LIVE" and w.regs["pos_lut_state"] == pt.STATES.index("LIVE")
    np.testing.assert_array_equal(np.frombuffer(points, "<i2"), t.points)
    fetches = [c for p in range(pt.PAGES)
               for c in (("write", bytes([p, pt.FETCH]).hex()), ("read", AT[pt.POINTS][0], 64))]
    assert w.log == [("field", pt.WINDOW), ("field", pt.POINTS), ("get", "pos_lut_state"), *fetches]
    assert pt.fetch(2) == pt.page_bytes(t.points, 2)


def test_the_window_is_where_the_servo_places_it_and_refused_where_a_store_cannot_reach_it(monkeypatch):
    moved = {pt.WINDOW: (0x2c0, 1, b"\x00"), pt.POINTS: (0x2c2, 64, bytes(64))}
    sent = []
    monkeypatch.setattr(pt.osc, "field", moved.get)
    monkeypatch.setattr(pt.osc, "write", lambda addr, data: sent.append((addr, data)))
    monkeypatch.setattr(pt.osc, "read", lambda addr, n: sent.append((addr, n)) or bytes(n))
    assert pt.window() == (0x2c0, 0x2c2)
    pt.fetch(3)
    assert sent == [(0x2c0, bytes([3, pt.FETCH])), (0x2c2, 64)]
    monkeypatch.setattr(pt.osc, "field", {pt.WINDOW: moved[pt.WINDOW]}.get)
    with pytest.raises(pt.settings.Refused, match="names no pos_lut_points"):
        pt.window()
    monkeypatch.setattr(pt.osc, "field", {**moved, pt.POINTS: (0x2c4, 64, bytes(64))}.get)
    with pytest.raises(pt.settings.Refused, match="at 0x2c4, not two bytes behind pos_lut_page at 0x2c0"):
        pt.window()


def test_osc_read_parses_the_hex_dump(monkeypatch):
    dump = "0x019e  00 01 02 03 04 05 06 07 08 09 0a 0b 0c 0d 0e 0f\n0x01ae  10 11\n"
    seen = []
    monkeypatch.setattr(pt.osc, "run", lambda *a, **kw: seen.append(a) or dump)
    assert pt.osc.read(0x19e, 18) == bytes(range(18))
    assert seen == [("read", "0x19e", 18)]
    with pytest.raises(RuntimeError, match="unexpected output"):
        pt.osc.read(0x19e, 64)
    pt.osc.write(0x19c, bytes([0, pt.COMMIT]))
    assert seen[-1] == ("write", "0x19c", "0003")
