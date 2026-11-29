"""Synthetic `osc-lab track` captures for the scorecard's tests: the files
the tool writes (track.csv, segments.csv, meta.json) and the plan.json the
runner puts beside them, from rows a test chooses or from a fake servo
that answers a schedule, a board's wide-code result file, the constant
state a fake servo answers `osc-bus` with, and a fake servo that takes the
writes of an install, a SAVE and a reboot.

A test fixture, not a model of record. `fake_track` runs each goal as a
first-order approach at a speed cap, its duty the error's sign at a fixed
share of the period, its current a fixed count per duty.
"""
import hashlib
import json
import subprocess
from pathlib import Path

import numpy as np
import pandas as pd

from oscnb import boards, postable, scorecard, settings, widecodes

HEADER = ("seg,goal,tick,window_valid,pos,current,current_trough,duty_counts,vdiff,vbus,"
          "current_raw,vmotor_a,vmotor_b,vbus_raw,ntc_raw,vref_raw").split(",")
SEG_HEADER = ("seg,kind,field,value,ms,tick0,slot_wait_ms,slot_late_ms,slots_missed,rows,rows_dropped,t_start,t_end,"
              "vbus_raw,ntc_raw,theta_hat_q16,omega_hat_cps,t_winding_cc,i_lim_counts,limit_flags,fault_flags,pos,"
              "i_tick_counts,current_bias_counts,fault_code,omega_hat_src").split(",")
ZERO = 1210           # the shunt's raw zero
I_PER_DUTY = 0.2      # raw current counts per duty count
WINDOW_MIN = 64       # a drive window under this many duty counts reads no current
BOARD = boards.BOARDS[boards.DEFAULT]
GOAL_PERIOD_S = scorecard.testset().GOAL_PERIOD_S


def meta(center, guard, tick_hz, config=None, lut_state="IDENTITY"):
    return {"center": center, "guard": list(guard), "tick_hz": tick_hz, "ended": "ok",
            "config": config or {"p_kp_q88": 40212, "pos_deadband_counts": 4},
            "sense": BOARD.sense,
            "plant": {"lut_state": lut_state}, "pwm_period_ticks": 1200}


def write(out, segs, center, guard, tick_hz=20_000, tick0=60_000, gap_ticks=500,
          plan=None, config=None, lut_state="IDENTITY", polls=None, goal_period_ms=None):
    """One capture into `out`. `segs` are (item, goal, pos, duty) per
    schedule item, the arrays one value a row; tick0 starts at `tick0` and
    each segment opens `gap_ticks` after the last, wrapping at 2^16, its
    t_start the host's clock on the same axis. `polls` are a column of
    segments.csv each, one value an item; the rest are left empty. With
    `goal_period_ms` the meta says the run held its goals to that period,
    as `osc-lab track --goal-period-ms` writes it, the goals held and late
    counted off the `slot_late_ms` column of `polls` as the tool counts
    them: late is more than a tick."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    frames, seg_rows = [], []
    t = tick0
    for k, (item, goal, pos, duty) in enumerate(segs):
        n = len(pos)
        duty = np.asarray(duty, int)
        valid = np.abs(duty) >= WINDOW_MIN
        raw = np.round(ZERO + np.abs(duty) * I_PER_DUTY * valid).astype(int)
        frames.append(pd.DataFrame({
            "seg": k, "goal": goal, "tick": np.arange(n), "window_valid": valid.astype(int),
            "pos": np.round(pos).astype(int), "current_trough": ZERO, "duty_counts": duty,
            "current_raw": raw, "vmotor_a": 600, "vmotor_b": 600}))
        kind, rest = item.split("@")[0], item.split("@")[1]
        value = kind.split(":")[1] if kind.startswith("goal:") else ""
        seg_rows.append({"seg": k, "kind": "goal" if value else "hold", "value": value, "ms": rest,
                         "tick0": t % 65536, "rows": n, "rows_dropped": 0,
                         "t_start": (t - tick0) / tick_hz, "t_end": (t - tick0 + n) / tick_hz,
                         **{c: v[k] for c, v in (polls or {}).items()}})
        t += n + gap_ticks
    pd.concat(frames).reindex(columns=HEADER).to_csv(out / "track.csv", index=False)
    pd.DataFrame(seg_rows).reindex(columns=SEG_HEADER).to_csv(out / "segments.csv", index=False)
    doc = meta(center, guard, tick_hz, config, lut_state)
    if goal_period_ms is not None:
        late = [ms for ms in (polls or {}).get("slot_late_ms", ()) if ms is not None]
        doc["goal_period"] = {"ms": goal_period_ms, "held": len(late),
                              "late": sum(ms * tick_hz / 1000 > 1 for ms in late)}
    (out / "meta.json").write_text(json.dumps(doc))
    if plan is not None:
        (out / "plan.json").write_text(json.dumps(plan))
    return out


def rows_of(ms, tick_hz):
    return int(ms * tick_hz / 1000)


def fake_track(out, schedule, start, tick_hz=2_000, tau_s=0.03, max_cps=1500.0,
               duty_counts=600, deadband=4, goal_period_ms=None):
    """A servo that answers `schedule` from `start` counts; writes the
    capture (no plan) and returns where the shaft ended. Its meta names
    the middle of the guard as the center, as `osc-lab track` does. With
    `goal_period_ms` every goal right after a goal shorter than the period
    is held to it and on time."""
    plan = json.loads((Path(out) / "plan.json").read_text())
    guard = plan["guard_counts"]
    center = guard[0] + (guard[1] - guard[0]) // 2
    dt = 1 / tick_hz
    pos = float(start)
    goal = round(start)
    segs = []
    for item in schedule:
        n = rows_of(int(item.split("@")[1]), tick_hz)
        if item.startswith("goal:"):
            goal = int(item.split(":")[1].split("@")[0])
        p = np.empty(n)
        d = np.empty(n, int)
        for i in range(n):
            err = goal - pos
            step = np.clip(err * dt / tau_s, -max_cps * dt, max_cps * dt)
            pos += step
            p[i] = pos
            d[i] = 0 if abs(err) <= deadband else int(np.sign(err)) * duty_counts
        segs.append((item, goal, p, d))
    # the burst and the host's overhead, as a 20 ms goal item really runs
    gap = round((GOAL_PERIOD_S - 0.020) * tick_hz)
    polls = None
    if goal_period_ms is not None:
        short = [item.startswith("goal:") and int(item.split("@")[1]) < goal_period_ms for item in schedule]
        held = [k > 0 and short[k - 1] and item.startswith("goal:") for k, item in enumerate(schedule)]
        polls = {"slot_late_ms": [0.0 if h else None for h in held],
                 "slots_missed": [0 if h else None for h in held]}
    write(out, segs, center, guard, tick_hz=tick_hz, gap_ticks=gap, plan=plan, polls=polls,
          goal_period_ms=goal_period_ms)
    return pos


def wide_result(path, codes, root=None):
    """A board's wide-code result file at `path`, the bands and the slots
    as `widecodes find` writes them. `codes` are (stuck, skipped) or
    (stuck, skipped, ratio), the ratio that of a code reading its own rows
    and the skipped codes' when left out. Returns what a rung names: the
    file, from `root` when given, and its sha1."""
    bands = [widecodes.Band(c[0], c[1], float(c[2] if len(c) > 2 else 1 + c[1])) for c in codes]
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({
        "wide_codes": [{"stuck_code": b.stuck, "skipped": b.skipped, "ratio": b.ratio, "wide": b.wide,
                        "representable": b.representable, "slot": b.slot, "value_q4": b.value} for b in bands],
        widecodes.FIELD: list(widecodes.slots(bands))}))
    return {"file": str(path.relative_to(root) if root else path),
            "sha1": hashlib.sha1(path.read_bytes()).hexdigest()}


# the position table's window and its state, page then cmd then points then
# state as a servo places them, at this fake's own places
LUT_FIELDS = {"pos_lut_page": (0xdc, 1, "rw", "uint"), "pos_lut_points": (0xde, 64, "rw", "bytes"),
          "pos_lut_state": (0x11e, 1, "ro", "uint")}
# the profiles, whose address ends the saved run, at this fake's own place
PROFILE_FIELDS = {"profile_words": (0xb8, 8, "rw", "bytes")}


class Servo:
    """The constant state a fake servo answers `osc-bus` with: the model
    number in the identity block, the bus id and a few CONFIG and CALIB
    fields where its descriptor places them, a byte no field names among
    them, the profiles behind them, the first fields of CONTROL after
    them, the position table behind its window and the status report.
    The places are not a real servo's, the saved run 0x10 up to the
    profiles at 0xb8 and CONTROL from 0xc0, so a span read off this
    servo comes from its descriptor alone."""

    # name: (addr, width, access, kind), in table order
    FIELDS = {"model_number": (0x00, 2, "ro", "uint"), "id": (0x10, 1, "rw", "uint"),
              "p_kp_q88": (0x40, 2, "rw", "uint"),
              "pos_deadband_counts": (0x42, 2, "rw", "uint"), "drive_polarity": (0x4b, 1, "rw", "bool"),
              "r_q12": (0x80, 2, "rw", "uint"), widecodes.FIELD: (0x91, 16, "rw", "bytes"),
              **PROFILE_FIELDS, "torque_enable": (0xc0, 1, "rw", "bool"), **LUT_FIELDS}
    STORED = {"model_number": 257, "id": 1, "p_kp_q88": 40212, "pos_deadband_counts": 4, "drive_polarity": 1,
              "r_q12": 17100, widecodes.FIELD: bytes([0, 0, 0, 88] + [0] * 12)}
    UNNAMED = 0x7f

    def __init__(self):
        self.pages = [bytes(2 * postable.PAGE_POINTS)] * postable.PAGES
        self.window = bytes(2 * postable.PAGE_POINTS)
        self.settings, self.refused, self.unsaved = "loaded", "none", False
        self.table = bytearray(0x120)
        self.log = []
        self.reboot()

    def reboot(self):
        """The stored fields back, as `osc-bus reboot` brings them."""
        for name, v in self.STORED.items():
            self.set(name, v)

    def set(self, name, v):
        addr, width, _, kind = self.FIELDS[name]
        self.table[addr:addr + width] = v if kind == "bytes" else int(v).to_bytes(width, "little", signed=kind == "int")

    def decoded(self, name):
        addr, width, _, kind = self.FIELDS[name]
        raw = bytes(self.table[addr:addr + width])
        if kind == "bytes":
            return raw.hex(" ")
        v = int.from_bytes(raw, "little", signed=kind == "int")
        return ("on" if v else "off") if kind == "bool" else v

    def get(self, name):
        self.log.append(("get", name))
        return self.decoded(name)

    def dump(self):
        self.log.append(("dump",))
        return [(addr, name, access, self.decoded(name)) for name, (addr, _, access, _) in self.FIELDS.items()]

    def field(self, name):
        self.log.append(("field", name))
        if name not in self.FIELDS:
            return None
        addr, width = self.FIELDS[name][:2]
        return addr, width, bytes(self.table[addr:addr + width])

    def write(self, addr, data):
        self.log.append(("write", addr, bytes(data)))
        assert addr == self.FIELDS[postable.WINDOW][0] and data[1] == postable.FETCH, "the fake window only fetches"
        self.window = self.pages[data[0]]

    def read(self, addr, n):
        self.log.append(("read", addr, n))
        if addr == self.FIELDS[postable.POINTS][0]:
            return self.window[:n]
        return bytes(self.table[addr:addr + n])

    def status(self):
        self.log.append(("status",))
        return (f"id 1: model 0x0101\n      fault 0x00  unsaved {str(self.unsaved).lower()}  trim 0\n"
                f"      settings {self.settings}\n      refused  {self.refused}\n")

    def stub(self, monkeypatch, regs=dict):
        """`osc-bus`'s reads and its window write answered by this servo;
        `get` reads `regs()` first, a fixture's own registers. Returns the
        servo."""
        def get(name):
            own = regs()
            return own[name] if name in own else self.get(name)

        monkeypatch.setattr(scorecard.osc, "get", get)
        for name in ("dump", "field", "write", "read", "status"):
            monkeypatch.setattr(scorecard.osc, name, getattr(self, name))
        return self


class Bench(Servo):
    """The fake servo with the writes an install makes: `osc-bus set` by
    name, refused where it would put the low soft limit at or past the
    high one, the table's STORE and COMMIT behind the window (a COMMIT
    of all-zero points lands IDENTITY, or LIVE with `zero_live`, as a
    firmware that judges only the shape lands it), the slots, the SAVE
    and the reboot. With `stale` every boot reads `defaults: CALIB`, as
    an image whose CALIB layout is newer than the saved one.
    The soft limits also take one write of both at the low one's
    address, 0 / 0 among the pairs it takes. A write of a CONFIG or
    CALIB field, a STORE or a COMMIT reads unsaved until a SAVE or a
    reboot. `drop`
    names fields whose write is answered and not taken, `drift` a field
    whose write moves another too."""

    FIELDS = {"model_number": (0x00, 2, "ro", "uint"), "id": (0x10, 1, "rw", "uint"),
              "pos_min_soft_counts": (0x28, 4, "rw", "uint"), "pos_max_soft_counts": (0x2c, 4, "rw", "uint"),
              "p_kp_q88": (0x40, 2, "rw", "uint"), "pos_deadband_counts": (0x42, 2, "rw", "uint"),
              "current_limit_counts": (0x48, 2, "rw", "uint"), "stall_response": (0x4a, 1, "rw", "enum"),
              "drive_polarity": (0x4b, 1, "rw", "bool"), "stall_omega_max_cps": (0x50, 2, "rw", "uint"),
              "r_q12": (0x80, 2, "rw", "uint"), "recip_ke_q610": (0x82, 2, "rw", "uint"),
              widecodes.FIELD: (0x91, 16, "rw", "bytes"),
              "tick_hz": (0xa2, 2, "ro", "uint"), "raw_min": (0xa4, 2, "rw", "uint"),
              "raw_max": (0xa6, 2, "rw", "uint"),
              **PROFILE_FIELDS, "torque_enable": (0xc0, 1, "rw", "bool"), **LUT_FIELDS}
    STORED = {**Servo.STORED, "id": 1, "pos_min_soft_counts": 314, "pos_max_soft_counts": 3560,
              "current_limit_counts": 554, "stall_response": 0, "stall_omega_max_cps": 500, "recip_ke_q610": 11817,
              "tick_hz": 20000, "raw_min": 82, "raw_max": 3792}
    VARIANTS = ("Fault", "Yield")

    def __init__(self):
        self.drop, self.drift, self.flash, self.torn, self.zero_live = set(), {}, None, {}, False
        self.stale = False
        super().__init__()

    def reboot(self):
        """The stored state back: the board's defaults and the identity
        table, or what the last SAVE programmed, CONFIG and CALIB with
        the table's points, `torn` fields reading as a save that did not
        land leaves them."""
        super().reboot()
        self.pages = [bytes(2 * postable.PAGE_POINTS)] * postable.PAGES
        self.settings, self.unsaved = "loaded", False
        if self.flash:
            self.table[:0xc0], self.pages = self.flash[0], list(self.flash[1])
        if self.stale:
            self.settings = "defaults: CALIB"
        for name, v in self.torn.items():
            self.set(name, v)
        self.set("pos_lut_state", postable.STATES.index("LIVE" if any(any(p) for p in self.pages) else "IDENTITY"))

    def decoded(self, name):
        if self.FIELDS[name][3] != "enum":
            return super().decoded(name)
        v = self.table[self.FIELDS[name][0]]
        return f"{self.VARIANTS[v]} ({v})"

    def get(self, name):
        # `osc-bus get` is read up to the first space, an enum as its name
        v = super().get(name)
        return v.split()[0] if self.FIELDS[name][3] == "enum" else v

    def set_(self, name, value):
        self.log.append(("set", name, value))
        kind = self.FIELDS[name][3]
        v = (self.VARIANTS.index(value) if kind == "enum" else {"on": 1, "off": 0}[value] if kind == "bool"
             else int(value))
        soft = {n: self.decoded(n) for n in ("pos_min_soft_counts", "pos_max_soft_counts")}
        if name in soft and {**soft, name: v}["pos_min_soft_counts"] >= {**soft, name: v}["pos_max_soft_counts"]:
            raise subprocess.CalledProcessError(1, ["osc-bus", "set", name, value])
        if name not in self.drop:
            self.set(name, v)
        if name in self.drift:
            self.set(*self.drift[name])
        self.unsaved |= self.FIELDS[name][0] < 0xc0

    def write(self, addr, data):
        self.log.append(("write", addr, bytes(data)))
        if addr == self.FIELDS[widecodes.FIELD][0]:
            self.table[addr:addr + len(data)] = data
            return
        if addr == self.FIELDS["pos_min_soft_counts"][0]:
            assert len(data) == 8, "the soft limits go as one write of both"
            lo, hi = (int.from_bytes(data[k:k + 4], "little", signed=True) for k in (0, 4))
            if (lo, hi) != (0, 0) and lo >= hi:
                raise subprocess.CalledProcessError(1, ["osc-bus", "write", hex(addr), bytes(data).hex()])
            for name in ("pos_min_soft_counts", "pos_max_soft_counts"):
                if name not in self.drop:
                    self.set(name, lo if name == "pos_min_soft_counts" else hi)
            self.unsaved = True
            return
        assert addr == self.FIELDS[postable.WINDOW][0]
        page, cmd = data[0], data[1]
        if cmd == postable.STORE:
            self.pages[page] = bytes(data[2:])
            self.set("pos_lut_state", postable.STATES.index("LOADING"))
            self.unsaved = True
        elif cmd == postable.COMMIT:
            live = self.zero_live or any(any(p) for p in self.pages)
            self.set("pos_lut_state", postable.STATES.index("LIVE" if live else "IDENTITY"))
            self.unsaved = True
        else:
            self.window = self.pages[page]

    def run(self, *args, **kw):
        self.log.append(("run", *args))
        if args[0] == "save":
            if self.decoded("torque_enable") == "on":
                raise subprocess.CalledProcessError(1, ["osc-bus", "save"])
            self.flash = (bytes(self.table[:0xc0]), list(self.pages))
            self.unsaved = False
        elif args[0] == "reboot":
            self.reboot()

    def bus_baud(self):
        return 3_000_000

    def stub(self, monkeypatch, regs=dict):
        super().stub(monkeypatch, regs)
        for name in ("set_", "run", "bus_baud"):
            monkeypatch.setattr(scorecard.osc, name, getattr(self, name))
        monkeypatch.setattr(settings.time, "sleep", lambda s: None)
        return self

    def wrote(self):
        """The calls that change the servo, the FETCH of a page left out."""
        return [c for c in self.log if c[0] in ("set", "run")
                or (c[0] == "write" and not (c[1] == self.FIELDS[postable.WINDOW][0] and c[2][1] == postable.FETCH))]


# the scorecard's test limits of motion on the raw pot's count of the pair's stage 3 pot-table result
TEST_MOTION_RAW = {"velocity_limit_cps": 1410, "accel_limit_q88": 3609}


class Moving(Bench):
    """The fake servo with the limits of motion, stored at the
    scorecard's own on the raw pot's count, and the angle map a table
    over its stops gives, 0 deg at their midpoint, so a rung on a set
    adopted from it writes nothing."""

    FIELDS = dict(sorted({**Bench.FIELDS, "velocity_limit_cps": (0x44, 2, "rw", "uint"),
                          "accel_limit_q88": (0x46, 2, "rw", "uint"), "angle_min_cdeg": (0xa8, 2, "rw", "int"),
                          "angle_max_cdeg": (0xaa, 2, "rw", "int")}.items(), key=lambda kv: kv[1][0]))
    STORED = {**Bench.STORED, **TEST_MOTION_RAW, "angle_min_cdeg": -9000, "angle_max_cdeg": 9000}
