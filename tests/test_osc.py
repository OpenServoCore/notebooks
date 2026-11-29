"""Which tool an `oscnb.osc` call runs: `osc-bus` by default, the one `using`
names for the calls of its body and no longer, `osc-lab` for the capture
verbs whatever `using` says, and what a record holds of a tool."""
import hashlib
import subprocess

import pytest

from oscnb import osc


# where the fake servo's descriptor places the fields of the default TEL rows
PLACES = {"pos": (0x236, 2), "vbus_raw": (0x238, 2), "current_raw": (0x23c, 2), "vmotor_b": (0x240, 2),
          "duty_ticks": (0x242, 2), "current_trough": (0x244, 2)}


def got(name):
    """`osc-bus get`'s line for a field of PLACES."""
    addr, width = PLACES[name]
    return f"{name} = 0 (addr 0x{addr:x}, {width} B, raw {' '.join(['00'] * width)})\n"


@pytest.fixture
def ran(monkeypatch):
    """Every command line the module starts, none run; a `get` of a field
    of PLACES is answered with its place."""
    cmds = []

    def fake_run(cmd, **kw):
        cmds.append(cmd)
        out = got(cmd[4]) if cmd[3:4] == ["get"] and cmd[4] in PLACES else "p_kp_q88 = 5\n"
        return subprocess.CompletedProcess(cmd, 0, stdout=out, stderr="bus at 3000000 baud\n")

    monkeypatch.setattr(osc.subprocess, "run", fake_run)
    monkeypatch.setattr(osc.subprocess, "Popen", lambda cmd, **kw: cmds.append(cmd))
    return cmds


def every_call(tmp_path):
    """One of each kind of call: the verbs through `run`, the ping, the
    flash, the clapper and a started tool, then the three capture verbs."""
    osc.get("p_kp_q88")
    osc.set_("p_kp_q88", 5)
    osc.run("reboot")
    osc.bus_baud()
    osc.flash(tmp_path / "fw.bin")
    osc.clapper(tmp_path / "clap.csv", 3)
    osc.start("status")
    osc.track(tmp_path / "t", "position", ["hold@500"])
    osc.bursts(tmp_path / "b", [10])
    osc.sweep(tmp_path / "s", [10])
    osc.sweep(tmp_path / "s", [10], background=True)


def tools(bus):
    """Which tool each call of `every_call` runs: the default rows of the
    track and the two sweeps are placed through `osc-bus` first."""
    lab = osc.LAB
    return [bus] * 8 + [bus] * 3 + [lab, lab] + [bus] * 2 + [lab] + [bus] * 2 + [lab]


def test_using_names_the_tool_of_every_osc_call_in_its_body_and_no_other(ran, tmp_path):
    every_call(tmp_path)
    assert [c[0] for c in ran] == tools(osc.TOOL) and osc.tool() == osc.TOOL
    ran.clear()
    with osc.using("new/osc"):
        assert osc.tool() == "new/osc"
        every_call(tmp_path)
        with osc.using(None):
            osc.run("status")
        with osc.using(tmp_path / "other"):
            osc.run("status")
        osc.run("status")
    # the flash pings first, with the tool that flashes
    assert [c[0] for c in ran] == tools("new/osc") + ["new/osc", str(tmp_path / "other"), "new/osc"]
    ran.clear()
    with pytest.raises(RuntimeError, match="stop"):
        with osc.using("new/osc"):
            raise RuntimeError("stop")
    osc.run("status")
    assert ran == [[osc.TOOL, "-i", osc.ID, "status"]]


def test_a_track_names_the_goal_period_only_when_it_is_given_one(ran, tmp_path):
    osc.track(tmp_path / "t", "position", ["goal:2100@20", "goal:2101@20"], goal_period_ms=25.6)
    osc.track(tmp_path / "t", "position", ["hold@500"])
    held, free = [c for c in ran if c[0] == osc.LAB]
    assert held[held.index("--goal-period-ms") + 1] == "25.6"
    assert "--goal-period-ms" not in free


def tool_file(path, body):
    path.write_text(f"#!/bin/sh\n{body}\n")
    path.chmod(0o755)
    return path


def test_a_record_holds_a_tools_sha1_and_its_version_line_and_no_path(tmp_path):
    new = tool_file(tmp_path / "osc-new", 'echo "osc 0.2.0 (a98647e8)"')
    old = tool_file(tmp_path / "osc-old", "echo 'error: unexpected argument --version' >&2; exit 2")
    with osc.using(new):
        assert osc.identity() == {"sha1": hashlib.sha1(new.read_bytes()).hexdigest(),
                                  "version": "osc 0.2.0 (a98647e8)"}
    # a tool with no such flag is still named by its binary
    with osc.using(old):
        assert osc.identity() == {"sha1": hashlib.sha1(old.read_bytes()).hexdigest(), "version": None}
    with osc.using(tmp_path / "nowhere"):
        assert osc.identity() is None


def test_the_travel_is_the_soft_limits_or_the_physical_stops_while_they_are_off(monkeypatch):
    regs = {"pos_min_soft_counts": 314, "pos_max_soft_counts": 3560}
    read = []

    def get(name):
        read.append(name)
        return regs[name]

    monkeypatch.setattr(osc, "get", get)
    assert osc.travel() == (314, 3560) and read == list(osc.SOFT)
    regs.update(pos_min_soft_counts=0, pos_max_soft_counts=0, pos_min_phys_counts=82, pos_max_phys_counts=3792)
    assert osc.travel() == (82, 3792)
    # one side 0 is a pair like any other
    regs.update(pos_max_soft_counts=3560)
    assert osc.travel() == (0, 3560)


def test_the_soft_limits_go_as_one_write_of_both_at_the_low_ones_address(monkeypatch):
    places = {"pos_min_soft_counts": (0x28, 4, b""), "pos_max_soft_counts": (0x2c, 4, b"")}
    wrote = []
    monkeypatch.setattr(osc, "field", places.get)
    monkeypatch.setattr(osc, "write", lambda addr, data: wrote.append((addr, bytes(data))))
    osc.set_soft(0, 0)
    osc.set_soft(-50, 3560)
    assert wrote == [(0x28, bytes(8)), (0x28, (-50).to_bytes(4, "little", signed=True) + (3560).to_bytes(4, "little"))]
    places["pos_max_soft_counts"] = (0x30, 4, b"")
    with pytest.raises(RuntimeError, match="does not place pos_max_soft_counts right behind"):
        osc.set_soft(0, 0)


def test_the_default_rows_are_placed_by_the_servos_descriptor(ran, tmp_path):
    # at these places they are the rows that were typed as addresses
    assert osc.row(osc.CHUNKS_RAW) == "0x238+12"
    assert osc.row(osc.CHUNKS_TROUGH) == "0x238+2,0x23c+10"
    assert osc.row(osc.CHUNKS_REST) == "0x236+12"
    assert osc.row(osc.CHUNKS_SERVO) == "0x236+2,0x23c+10"
    ran.clear()
    osc.track(tmp_path / "t", "position", ["hold@500"])
    assert [c[4] for c in ran[:-1]] == ["pos", "current_raw", "current_trough"]
    assert ran[-1][ran[-1].index("--tel-chunks") + 1] == "0x236+2,0x23c+10"
    # text goes to the tool as it stands
    osc.sweep(tmp_path / "s", [10], tel_chunks="0x258+8")
    assert ran[-1][ran[-1].index("--tel-chunks") + 1] == "0x258+8"


def test_a_row_follows_its_fields_and_is_refused_where_the_descriptor_cannot_place_it(monkeypatch):
    moved = {"pos": (0x5e, 2, b""), "current_raw": (0x64, 2, b""), "current_trough": (0x6c, 2, b"")}
    monkeypatch.setattr(osc, "field", moved.get)
    assert osc.row(osc.CHUNKS_SERVO) == "0x5e+2,0x64+10"
    with pytest.raises(RuntimeError, match="names no vbus_raw"):
        osc.row(osc.CHUNKS_TROUGH)
    with pytest.raises(RuntimeError, match="places pos ahead of current_raw"):
        osc.row([("current_raw", "pos")])
