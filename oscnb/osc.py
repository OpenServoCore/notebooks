"""The `osc-bus` and `osc-lab` tools from a capture script.

`osc-lab` is the capture instrument: `sweep()`, `bursts()` and `track()` run
it. It installs with `cargo install --locked --path osc-lab` from this repo,
and is found on the PATH or named by the OSC_LAB environment variable. Every
other call (get, set, dump, read, write, status, ping, baud, flash) runs `osc-bus`, on
the PATH (`cargo install --path tools/osc-bus` in the firmware repo) or named by
the OSC_BUS environment variable, or for the calls of one body by `using`: an
image whose table differs is spoken to by the `osc-bus` built from its own tree.
Every call addresses one servo id, OSC_ID or 1.
The tools print their connection status on stderr and their output on
stdout, so stdout is parsed and stderr is passed through.
"""
import hashlib
import os
import re
import shutil
import subprocess
from contextlib import contextmanager
from pathlib import Path

TOOL = os.environ.get("OSC_BUS", "osc-bus")
LAB = os.environ.get("OSC_LAB", "osc-lab")
ID = os.environ.get("OSC_ID", "1")
_using = []     # the tools `using` has in force, the innermost last


def tool():
    """The `osc-bus` a call goes through now: the one `using` names for the
    body the call is in, else TOOL."""
    return _using[-1] if _using else TOOL


@contextmanager
def using(path):
    """`path` as the `osc-bus` of every call made in the body, read when the
    call is made; the tool of before is back when the body ends or
    raises. `osc-lab` is not `osc-bus` and stays LAB. None changes nothing."""
    if path is None:
        yield
        return
    _using.append(str(path))
    try:
        yield
    finally:
        _using.pop()


def identity():
    """What a record can hold of the `osc-bus` in force without its path:
    the sha1 of the binary and its `--version` line, None from a tool
    that has no such flag. None when no such tool is found."""
    path = shutil.which(tool())
    if path is None:
        return None
    r = subprocess.run([path, "--version"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True)
    return {"sha1": hashlib.sha1(Path(path).read_bytes()).hexdigest(),
            "version": (last_line(r.stdout) or None) if r.returncode == 0 else None}


def run(*args, capture=False, check=True, lab=False):
    """Run `<tool> -i <id> <args>`, `osc-bus` or with `lab` `osc-lab`; returns
    stdout when `capture`."""
    cmd = [LAB if lab else tool(), "-i", ID, *map(str, args)]
    r = subprocess.run(cmd, stdout=subprocess.PIPE if capture else None, text=True, check=check)
    return r.stdout if capture else None


def start(*args, lab=False):
    """`<tool> -i <id> <args>` started and left running: the Popen, for a
    caller that acts on the bench while the tool drives."""
    return subprocess.Popen([LAB if lab else tool(), "-i", ID, *map(str, args)], text=True)


def bus_baud():
    """The bus rate the tool finds, from its connection line on stderr."""
    r = subprocess.run([tool(), "-i", ID, "ping"], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)
    m = re.search(r"bus at (\d+) baud", r.stderr)
    if r.returncode != 0 or not m:
        raise RuntimeError(f"no servo answers: {r.stderr.strip()}")
    return int(m.group(1))


def require_3m():
    """A TEL stream at the control rate needs the 3 Mbps bus; refuse to
    record on a slower one rather than lose frames."""
    baud = bus_baud()
    if baud < 3_000_000:
        raise SystemExit(f"the bus is at {baud} baud; TEL needs 3000000 (osc-bus baud 3000000, then osc-bus save)")


def value(text):
    """A value as the tool prints it: an integer when it reads as one, else
    its words."""
    try:
        return int(text, 0)
    except ValueError:
        return text


def get(field):
    """One register's decoded value, as the tool prints it after `=`."""
    out = run("get", field, capture=True)
    m = re.search(rf"^{re.escape(field)} = (\S+)", out, re.M)
    if not m:
        raise RuntimeError(f"osc-bus get {field}: unexpected output {out!r}")
    return value(m.group(1))


def dump():
    """`osc-bus dump`: the whole control table, one (addr, name, access, value)
    a field of the servo's own descriptor, in table order. A value is the
    tool's whole text for it: an enum with its number, bytes as hex."""
    out = run("dump", capture=True)
    rows = [(int(m.group(1), 16), m.group(2), m.group(3), value(m.group(4)))
            for m in re.finditer(r"^(0x[0-9a-f]+)\s+(\S+)\s+(r[ow])\s+(.*\S)\s*$", out, re.M)]
    if not rows:
        raise RuntimeError(f"osc-bus dump: unexpected output {out!r}")
    return rows


def field(name):
    """(addr, width, raw bytes) of a register as the servo's own descriptor
    places it, off `osc-bus get`'s line; None when the descriptor names no such
    field (the tool's own error on stderr says why)."""
    out = run("get", name, capture=True, check=False) or ""
    m = re.search(rf"^{re.escape(name)} = .*\(addr (0x[0-9a-f]+), (\d+) B, raw ([0-9a-f ]*)\)\s*$", out, re.M)
    if not m:
        return None
    return int(m.group(1), 16), int(m.group(2)), bytes.fromhex(m.group(3))


def set_(field, value):
    """Write one register, volatile until a SAVE."""
    run("set", field, value)


SOFT = ("pos_min_soft_counts", "pos_max_soft_counts")
PHYS = ("pos_min_phys_counts", "pos_max_phys_counts")


def travel():
    """The servo's travel, (low, high) counts: its soft limits, or its
    physical stops while those are 0 / 0, off (protocol sec 5.8; core
    regions/config.rs ConfigPosSoft::or_stops)."""
    soft = tuple(get(f) for f in SOFT)
    return soft if soft != (0, 0) else tuple(get(f) for f in PHYS)


def set_soft(lo, hi):
    """Both soft limits in one write, volatile until a SAVE: the servo
    checks each side against the other as stored, so 0 / 0, off, is
    reached in no other way (protocol sec 5.8)."""
    lo_at, hi_at = field(SOFT[0]), field(SOFT[1])
    if lo_at is None or hi_at is None or lo_at[0] + lo_at[1] != hi_at[0]:
        raise RuntimeError(f"the servo's descriptor does not place {SOFT[1]} right behind {SOFT[0]}")
    write(lo_at[0], int(lo).to_bytes(4, "little", signed=True) + int(hi).to_bytes(4, "little", signed=True))


def write(addr, data):
    """`osc-bus write`: raw bytes at a table address, committed."""
    run("write", f"0x{addr:x}", bytes(data).hex())


READ_MAX = 252          # B, the most one status frame carries (protocol sec 5.1)


def read(addr, n):
    """`osc-bus read`: `n` raw bytes from a table address, off its hex dump,
    READ_MAX a call."""
    data = b""
    while len(data) < n:
        at, k = addr + len(data), min(READ_MAX, n - len(data))
        out = run("read", f"0x{at:x}", k, capture=True)
        got = b"".join(bytes.fromhex(m.group(1)) for m in re.finditer(r"^0x[0-9a-f]+\s+(.+)$", out, re.M))
        if len(got) != k:
            raise RuntimeError(f"osc-bus read 0x{at:x} {k}: unexpected output {out!r}")
        data += got
    return data


def status():
    return run("status", capture=True)


FLASH_RATE = 500_000    # baud, the bootloaders' rate for an install


def last_line(out):
    return next((s.strip() for s in reversed(re.split(r"[\r\n]", out or "")) if s.strip()), "")


def flash(image, rate=FLASH_RATE):
    """`osc-bus flash`: install the raw .bin `image` on this servo through its
    bootloader at `rate`, the bus at the rate the tool finds; returns when
    the tool has the app back. The tool's progress rewrites one line with
    carriage returns, so stdout is captured and only its last line shown;
    a failed install raises with that line."""
    cmd = [tool(), "-b", str(bus_baud()), "flash", str(image), "--rate", str(rate), ID]
    r = subprocess.run(cmd, stdout=subprocess.PIPE, text=True)
    last = last_line(r.stdout)
    if r.returncode != 0:
        raise RuntimeError(f"osc-bus flash {image}: exit {r.returncode}, {last or 'no output'}")
    print(last)
    return last


# The two speed fields under the table's later names, each to the column
# name a capture carried before: a recording holds either, and a reader
# takes both as the earlier one.
EARLIER = {"omega_hat_q16": "omega_hat_cps", "bench_omega_ref_q16": "omega_ref_cps"}


def row(spans):
    """A TEL row as `osc-lab` takes it, `addr+len` joined by `,`, placed by
    the servo's own descriptor: each span a field name, or a (first, last)
    pair for the run from the first's address to the end of the last."""
    parts = []
    for span in spans:
        first, last = (span, span) if isinstance(span, str) else span
        at = {}
        for name in dict.fromkeys((first, last)):
            at[name] = field(name)
            if at[name] is None:
                raise RuntimeError(f"the servo's descriptor names no {name}")
        start, end = at[first][0], at[last][0] + at[last][1]
        if end <= start:
            raise RuntimeError(f"the servo's descriptor places {last} ahead of {first}")
        parts.append(f"0x{start:x}+{end - start}")
    return ",".join(parts)


def row_text(tel_chunks):
    """`tel_chunks` as `osc-lab` takes it: text as it stands, spans by
    `row`."""
    return tel_chunks if isinstance(tel_chunks, str) else row(tel_chunks)


# The TEL rows below are spans of field names, which `row` places by the
# servo's own descriptor when a capture starts.

# The TEL row a static load wants, one chunk: vbus_raw, ntc_raw, current_raw,
# vmotor_a, vmotor_b, duty_ticks. The six are contiguous in the table and fill
# the 12-byte row, so the position, which a resistor has no use for, stays out
# and every stream carries the rail and the board temperature.
CHUNKS_RAW = (("vbus_raw", "duty_ticks"),)
# the rail, then current_raw to current_trough: the crest and the trough of the shunt with the taps and the duty, no NTC
CHUNKS_TROUGH = ("vbus_raw", ("current_raw", "current_trough"))

# The TEL row a rest stream wants: pos, then the same six less the duty, which
# a rest has no use for. The ADC's own 1.2 V reference, which gives VDD, is
# not in the tick block: the servo reads it once at boot, and a capture reads
# it once by name (`bench.read_vref`).
CHUNKS_REST = (("pos", "vmotor_b"),)

# The TEL row a servo capture wants: pos, then current_raw to current_trough,
# the crest and the trough of the shunt with the taps and the duty. The rail
# and the NTC stay out of the row; the runner polls them before each segment.
CHUNKS_SERVO = ("pos", ("current_raw", "current_trough"))


def sweep(out, duty, window_ms=150, baseline_ms=1000, rest_ms=500,
          dirs="both", tel_chunks=CHUNKS_RAW, static_load=True,
          stall=False, guard_lo=None, guard_hi=None, settle_ms=None,
          park=True, background=False):
    """`osc-lab sweep` into `out` (sweep.csv + meta.json). `duty` is the step
    list as the tool takes it, percent, with `then:`, `hold:`, `coast:` and
    `@MS` forms allowed. `stall` seeks the end stop in each direction and
    presses the rungs into it, `guard_lo` and `guard_hi` set the seek
    envelope in counts, `settle_ms` the still time before a rung, all as the
    tool takes them. `park` False leaves the shaft where the last rung left
    it, a stop press still wound, for the caller to center. `tel_chunks` is
    the TEL row, spans for `row` or text as the tool takes it. `background`
    returns the running Popen instead of waiting."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    args = ["sweep", "--out", out, "--duty-pct", ",".join(map(str, duty)),
            "--window-ms", window_ms, "--baseline-ms", baseline_ms,
            "--rest-ms", rest_ms, "--dirs", dirs]
    if tel_chunks:
        args += ["--tel-chunks", row_text(tel_chunks)]
    if static_load:
        args.append("--static-load")
    if stall:
        args.append("--stall")
    if not park:
        args.append("--no-park")
    for flag, value in (("--guard-lo", guard_lo), ("--guard-hi", guard_hi),
                        ("--settle-ms", settle_ms)):
        if value is not None:
            args += [flag, value]
    if background:
        return start(*args, lab=True)
    run(*args, lab=True)
    return out


def track(out, mode, schedule, tel_chunks=CHUNKS_SERVO, current_cap_ma=None,
          current_cap_ms=None, ntc_max_c=None, guard_lo=None, guard_hi=None,
          deadman_ms=None, deadman_check=False, center=True, goal_period_ms=None):
    """`osc-lab track` into `out` (track.csv, segments.csv + meta.json): the
    production image's `mode` loop (position, velocity or current) driven
    through `schedule`, the items as the tool takes them (`set:FIELD=VALUE`,
    `goal:VALUE@MS`, `hold@MS`, `rest@MS`), a list or one comma-joined
    string; `tel_chunks` as `sweep` takes it. The watchdog caps, the guard
    in counts and the dead-man as the tool takes them, None for the tool's
    default. `deadman_check` proves the image honors the dead-man first;
    `center` False leaves the shaft where the last item left it. `goal_period_ms` holds the goals of a train of
    short goals to a grid of that period on the servo's tick; None lets a
    goal go out as soon as the host is ready. A refusal (exit 2) or an
    abort (exit 3) raises."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    if not isinstance(schedule, str):
        schedule = ",".join(map(str, schedule))
    args = ["track", "--out", out, "--mode", mode, "--schedule", schedule,
            "--tel-chunks", row_text(tel_chunks)]
    for flag, value in (("--current-cap-ma", current_cap_ma), ("--current-cap-ms", current_cap_ms),
                        ("--ntc-max-c", ntc_max_c), ("--guard-lo", guard_lo),
                        ("--guard-hi", guard_hi), ("--deadman-ms", deadman_ms),
                        ("--goal-period-ms", goal_period_ms)):
        if value is not None:
            args += [flag, value]
    if deadman_check:
        args.append("--deadman-check")
    if not center:
        args.append("--no-center")
    run(*args, lab=True)
    return out


def clapper(path, flashes):
    """`osc-bus clapper`: `flashes` flashes of the STAT lamp, one CSV line per
    flash with the host time either side, into `path`."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w") as f:
        subprocess.run([tool(), "-i", ID, "clapper", "--flashes", str(flashes)],
                       stdout=f, text=True, check=True)
    return path


def bursts(out, pct, repeats=3, chans="diff", dirs="both", rest_ms=150, spin_ms=0):
    """`osc-lab burst` into `out` (burst-K.csv + meta.json): the ADC free running
    on the shunt and the taps through PWM periods around a duty step from
    rest, each duty by sign by repeat. The raw instrument, no fit.
    `spin_ms` drives each step's own duty that long before its arm, so a free
    rotor is captured spinning in steady state on both sides of the step."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    args = ["burst", "--out", out, "--duty-pct", ",".join(map(str, pct)), "--repeats", repeats,
            "--chans", chans, "--dirs", dirs, "--rest-ms", rest_ms]
    if spin_ms:
        args += ["--spin-ms", spin_ms]
    run(*args, lab=True)
    return out


class Limit:
    """A volatile current limit for a sitting: a resistor load draws more than
    the limit a servo holds, so the laps run under a wider one and the saved
    value comes back at the end. Use as a context manager."""

    def __init__(self, counts):
        self.counts = counts

    def __enter__(self):
        self.saved = get("current_limit_counts")
        set_("current_limit_counts", self.counts)
        return self

    def __exit__(self, *exc):
        set_("current_limit_counts", self.saved)
