"""The words of the firmware board config that stage 1 measures, for one
board, from its stage 1 results.

  uv run python -m oscnb.boardconfig <board-key> [--check FILE] [--root DIR]

prints them as toml, each word with a comment naming the result file and key
it comes from and the measured value, ready to merge into the board's toml in
osc-servo-firmware (`boards/<name>/<revision>.toml`): the `[calibration]`
words stage 1 measures, the settle table `[calibration.i_settle_gain]`, and
the whole `[characterization]` block. The other `[calibration]` words are the
parts' and the design's, not stage 1's, and are not printed. `vdd_mv` stays
the regulator's nominal: the config is one per revision, a unit's VDD moves
with the regulator's tolerance, and the servo reads its own reference at
boot. The conversions are the board config's own: the window scale k in
Q15, the terminal offset in Q4 counts, the low-side loop in milliohms, the
shunt's crest sample in ticks, and the slow-decay edge lags each the mean of
the graded rails' medians (`scales.Scales.edge_lags`) in Q4 ticks. Q words
round half away from zero.

The current window floor, the brake floor, the bridge's shortest pulse and
the settle table are printed once their results carry them (`settle-gain`,
and sample-timing's `bridge_min_ticks`); until then each is named on stderr
as not printed. The terminal window floors are not printed: sample-timing
grades them on its ladder's 12-tick rungs, and no rule in its results gives
the board config's floor.

`--check FILE` reads a board toml and compares the words the results give
with the file's, and exits 1 on a difference. `--root DIR` reads the
results of another notebooks checkout.

A result a printed word needs and the board does not have names the
experiment to run, and the run exits 1.
"""
import argparse
import math
import sys
import textwrap
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

from . import results, scales

STAGE = "1-board"
WIDTH = 77
Q4 = 16
Q15 = 1 << 15
U16 = (0, 0xFFFF)
I16 = (-0x8000, 0x7FFF)
RAIL_VOLTS = {"7v4": "7.4 V", "3v7": "3.7 V"}
# the board config's lag words by `Scales.edge_lags`' names
LAG_WORDS = (("shunt_on_lag_q4", "on", "shunt on"), ("tap_on_lag_q4", "tap_on", "tap on"),
             ("off_lag_q4", "off", "off"), ("shunt_settle_q4", "settle", "shunt settle"))
LAG_KEYS = {"on": "on_edge_lag", "tap_on": "tap_on_edge_lag", "off": "off_edge_lag",
            "settle": "shunt_settle"}
CAL = "calibration"
SETTLE = "calibration.i_settle_gain"
CHAR = "characterization"
SECTIONS = (CAL, SETTLE, CHAR)
# (word, experiment, result key, unit) of the [calibration] words other experiments' results carry once they exist
HOOKED = (("i_window_min_ticks", "settle-gain", "i_window_min_ticks", "ticks"),
          ("bias_brake_min_ticks", "settle-gain", "bias_brake_min_ticks", "ticks"),
          ("bridge_min_ticks", "sample-timing", "bridge_min_ticks", "ticks"))
NOT_FROM_STAGE1 = ("v_window_min_ticks, bemf_window_min_ticks: sample-timing grades the terminal floor on its "
                   "ladder's 12-tick rungs (v_floor_1pct_*), and no rule in its result gives the board config's "
                   "floor")


class Missing(Exception):
    """A result or a key of one a word needs, with the experiment that writes it."""

    def __init__(self, experiment, what, capture=True):
        self.experiment = experiment
        self.capture = capture
        super().__init__(what)


@dataclass
class Word:
    name: str
    value: object       # an int, or a list of ints for the settle table
    comment: list = field(default_factory=list)
    section: str = CHAR

    @property
    def path(self):
        return f"{self.section}.{self.name}"


def q_round(x):
    """Half away from zero."""
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


def _ranged(name, value, bounds):
    lo, hi = bounds
    if not lo <= value <= hi:
        raise ValueError(f"{name} = {value} does not fit the word's {lo} to {hi}")
    return value


def result_path(root, experiment, key):
    return Path(root) / "stages" / STAGE / experiment / "results" / f"{key}.json"


def _read(root, experiment, key):
    p = result_path(root, experiment, key)
    if not p.exists():
        raise Missing(experiment, f"no {experiment} result for {key} ({Path('stages', STAGE, experiment, 'results', p.name)})")
    return results.read_file(p)


def _optional(root, experiment, key):
    p = result_path(root, experiment, key)
    return results.read_file(p) if p.exists() else None


def _value(doc, experiment, key, *path):
    node = doc
    for part in path:
        if not isinstance(node, dict) or part not in node:
            raise Missing(experiment, f"the {experiment} result of {key} has no {' '.join(path)}, it predates the key",
                          capture=False)
        node = node[part]
    return node["value"]


def _plain(node):
    """A quantity's value, or the node itself when it is a plain value."""
    return node["value"] if isinstance(node, dict) and "value" in node else node


def _comment(text):
    return textwrap.wrap(text, WIDTH - 2)


def words(key, root=None):
    """The words stage 1 gives board `key`, from its results under `root`,
    this checkout when None: the hooked [calibration] words whose results
    exist, then [characterization]. Raises Missing for a
    result or a key a word needs and the board does not have."""
    root = results.ROOT if root is None else Path(root)
    timing = _read(root, "sample-timing", key)
    terminal = _read(root, "terminal-chain", key)
    bridge = _read(root, "bridge-states", key)
    src = {name: f"{name} results/{key}.json"
           for name in ("sample-timing", "terminal-chain", "bridge-states")}

    out = settle_words(key, root)

    k = _value(timing, "sample-timing", key, "window_scale")
    offset = _value(terminal, "terminal-chain", key, "terminal_offset_counts")
    loop = _value(bridge, "bridge-states", key, "low_side_loop_ohm")
    crest = _value(timing, "sample-timing", key, "crest_sample_ticks", "shunt")
    medians = {name: [_value(timing, "sample-timing", key, f"{LAG_KEYS[name]}_{r}") for r in scales.GRADED_RAILS]
               for name in LAG_KEYS}
    lags = scales.Scales(board=key, current_scale={}, terminal_chain={}, sample_timing=timing).edge_lags()
    out += [
        Word("window_scale_q15", _ranged("window_scale_q15", q_round(k * Q15), U16),
             _comment(f"{src['sample-timing']} window_scale, {k:.6f}: the k the identification notebook's seated "
                      "burst fit divides R and L by. Q15.")),
        Word("terminal_offset_q4", _ranged("terminal_offset_q4", q_round(offset * Q4), I16),
             _comment(f"{src['terminal-chain']} terminal_offset_counts, {offset:+.3f} counts off the driven tap "
                      "difference. Q4 counts.")),
        Word("brake_loop_mohm", _ranged("brake_loop_mohm", q_round(loop * 1e3), U16),
             _comment(f"{src['bridge-states']} low_side_loop_ohm, {loop:.4f} ohm.")),
        Word("crest_sample_ticks", _ranged("crest_sample_ticks", q_round(crest), U16),
             _comment(f"{src['sample-timing']} crest_sample_ticks shunt, {crest:g} ticks after the crest.")),
    ]
    rails = " and ".join(RAIL_VOLTS.get(r, r) for r in scales.GRADED_RAILS)
    seen = ", ".join(f"{label} {' / '.join(f'{v:g}' for v in medians[name])}" for _, name, label in LAG_WORDS)
    for i, (word, name, _) in enumerate(LAG_WORDS):
        comment = []
        if i == 0:
            comment = _comment(f"{src['sample-timing']} slow-decay edge lags, each the mean of its {rails} medians "
                               f"as oscnb scales.edge_lags takes it: {seen}. Q4 ticks.")
        out.append(Word(word, _ranged(word, q_round(lags[name] * Q4), U16), comment))
    return out


def settle_words(key, root=None):
    """The hook for the current window floor, the brake floor, the bridge's
    shortest pulse (`HOOKED`) and the settle table: the settle-gain
    result's `settle_gain` {start_ticks, q15} and sample-timing's
    `bridge_min_ticks`. A word whose result or key does not exist yet is
    left out; `pending` names it."""
    root = results.ROOT if root is None else Path(root)
    out = []
    docs = {e: _optional(root, e, key) for e in ("settle-gain", "sample-timing")}
    for word, experiment, rkey, unit in HOOKED:
        doc = docs[experiment]
        if doc is None or rkey not in doc:
            continue
        v = _plain(doc[rkey])
        out.append(Word(word, _ranged(word, q_round(v), U16),
                        _comment(f"{experiment} results/{key}.json {rkey}, {v:g} {unit}."), CAL))
    gain = docs["settle-gain"] and docs["settle-gain"].get("settle_gain")
    if gain:
        start = _plain(gain["start_ticks"])
        q15 = [_ranged("i_settle_gain q15", q_round(x), U16) for x in _plain(gain["q15"])]
        out.append(Word("start_ticks", _ranged("start_ticks", q_round(start), U16),
                        _comment(f"settle-gain results/{key}.json settle_gain: the Q15 gain of each 8-tick band "
                                 f"of drive width from {start:g} ticks."), SETTLE))
        out.append(Word("q15", q15, [], SETTLE))
    return out


def pending(ws):
    """The words the hook covers that `ws` does not carry yet, each with
    where it will come from."""
    have = {w.path for w in ws}
    out = [f"{CAL}.{word}: no {rkey} in the {experiment} result yet"
           for word, experiment, rkey, _ in HOOKED if f"{CAL}.{word}" not in have]
    if f"{SETTLE}.q15" not in have:
        out.append(f"{SETTLE}: no settle_gain in the settle-gain result yet")
    return out


def _value_text(value):
    if not isinstance(value, list):
        return str(value)
    lines = textwrap.wrap(", ".join(map(str, value)) + ",", WIDTH - 4)
    return "[\n" + "".join(f"    {s}\n" for s in lines) + "]"


def block(key, ws):
    head = {CAL: f"Stage 1 measurements of {key} (notebooks stages/1-board) for the board's [calibration]; its "
                 "other words are the parts' and the design's.",
            SETTLE: None,
            CHAR: f"Stage 1 characterization of {key} (notebooks stages/1-board), published read-only in CALIB "
                  "for the host; the firmware reads none of it. A board with no stage 1 states every word 0."}
    lines = []
    for section in SECTIONS:
        inside = [w for w in ws if w.section == section]
        if not inside:
            continue
        if lines:
            lines.append("")
        if head[section]:
            lines += [f"# {s}" for s in _comment(head[section])]
        lines.append(f"[{section}]")
        for w in inside:
            lines += [f"# {s}" for s in w.comment]
            lines.append(f"{w.name} = {_value_text(w.value)}")
    return "\n".join(lines) + "\n"


def _table(doc, section):
    node = doc
    for part in section.split("."):
        node = node.get(part, {}) if isinstance(node, dict) else {}
    return node


def compare(path, ws):
    """[(word, in the file, from the results)] for every word that differs,
    a word missing from either side as None. [characterization] is
    compared whole; of [calibration] only the words `ws` carries."""
    with open(path, "rb") as f:
        doc = tomllib.load(f)
    diff = []
    for section in SECTIONS:
        have = _table(doc, section)
        want = {w.name: w.value for w in ws if w.section == section}
        names = [*want, *(n for n in have if n not in want and section == CHAR)]
        diff += [(f"{section}.{n}", have.get(n), want.get(n)) for n in names if have.get(n) != want.get(n)]
    return diff


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m oscnb.boardconfig", description=__doc__.split("\n\n")[0])
    ap.add_argument("board", help="a board key of the registry, oscnb/boards.py")
    ap.add_argument("--check", metavar="FILE", help="a board toml to compare with the results")
    ap.add_argument("--root", metavar="DIR", help="the notebooks checkout to read results from")
    a = ap.parse_args(argv)
    root = results.ROOT if a.root is None else Path(a.root)
    try:
        ws = words(a.board, root)
    except Missing as e:
        run = f"uv run python -m oscnb.stage1 run {a.board} --only {e.experiment}"
        if e.capture and not (root / "telemetry" / a.board / e.experiment).exists():
            print(f"{e}. Run the {e.experiment} capture for {a.board} (OSC_BOARD={a.board} uv run python "
                  f"stages/{STAGE}/{e.experiment}/capture.py), then its notebook ({run}).", file=sys.stderr)
        else:
            print(f"{e}. Run its notebook ({run}).", file=sys.stderr)
        return 1
    for line in [*pending(ws), NOT_FROM_STAGE1]:
        print(f"not printed: {line}", file=sys.stderr)
    if a.check is None:
        sys.stdout.write(block(a.board, ws))
        return 0
    diff = compare(a.check, ws)
    for name, have, want in diff:
        print(f"{name}: {a.check} has {have}, the results give {want}")
    if diff:
        return 1
    print(f"{a.check}: the words stage 1 gives {a.board} match")
    return 0


if __name__ == "__main__":
    sys.exit(main())
