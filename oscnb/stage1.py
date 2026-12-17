"""Run the stage 1 notebooks of one board.

  uv run python -m oscnb.stage1 run <board-key> [--out DIR] [--only EXP ...]

executes each notebook with OSC_BOARD set to the board, in their dependency
order: rest-noise, current-scale, terminal-chain and sample-timing, then the
rest in the order of the stage's README, then any other notebook of the
stage. Each runs from its own folder, as `jupyter nbconvert --execute` runs
it, so its paths resolve in this checkout and its `results/<board>.json`
lands next to it; the executed copy goes to DIR, a new scratch folder
outside the repo when not given, and the committed notebook keeps its
outputs. An experiment whose capture the board does not have is skipped
with one line. The summary gives each notebook ok, failed or skipped, and
the run exits 1 when one failed.
"""
import argparse
import os
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

from . import results

STAGE = "1-board"
ORDER = ("rest-noise", "current-scale", "terminal-chain", "sample-timing", "ntc-curve", "opamp-temperature",
         "bridge-states", "pos-coupling", "compensation")
# the datasets an experiment reads in place of a capture of its own, under telemetry/
NEEDS = {"compensation": ("mg90-c__{board}/bemf-coast", "mg90-b__{board}/bemf-coast")}
TAIL_LINES = 12


@dataclass
class Step:
    experiment: str
    notebook: Path
    missing: list       # the datasets it reads that the board does not have, under telemetry/


@dataclass
class Outcome:
    experiment: str
    status: str         # ok, failed or skipped
    detail: str


def stage_dir(root=None):
    return (results.ROOT if root is None else Path(root)) / "stages" / STAGE


def experiments(root=None):
    """The stage's notebook folders in run order."""
    found = {p.parent.name: p for p in stage_dir(root).glob("*/*.ipynb") if p.stem == p.parent.name}
    return [e for e in ORDER if e in found] + sorted(e for e in found if e not in ORDER)


def needs(experiment, board):
    return [n.format(board=board) for n in NEEDS.get(experiment, ("{board}/" + experiment,))]


def plan(board, only=None, root=None):
    """The steps of a run, in order; `only` keeps the named experiments."""
    root = results.ROOT if root is None else Path(root)
    names = experiments(root)
    if only:
        unknown = [e for e in only if e not in names]
        if unknown:
            raise ValueError(f"no stage 1 notebook {', '.join(unknown)}; known: {', '.join(names)}")
        names = [e for e in names if e in only]
    return [Step(e, stage_dir(root) / e / f"{e}.ipynb",
                 [n for n in needs(e, board) if not (root / "telemetry" / n).exists()]) for e in names]


def execute(notebook, out_dir, board):
    """`jupyter nbconvert --execute` of `notebook` from its own folder,
    OSC_BOARD set, the executed copy written to `out_dir`: (exit code,
    the tool's output)."""
    env = dict(os.environ, OSC_BOARD=board)
    # the kernelspec starts `python` off the PATH: this interpreter's
    env["PATH"] = os.pathsep.join([str(Path(sys.executable).parent), env.get("PATH", "")])
    cmd = [sys.executable, "-m", "nbconvert", "--to", "notebook", "--execute", str(notebook),
           "--output-dir", str(out_dir), "--output", notebook.name]
    r = subprocess.run(cmd, cwd=notebook.parent, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                       text=True)
    return r.returncode, r.stdout


def run(board, out_dir, only=None, root=None, executor=execute, log=print):
    """Each step of the plan executed or skipped; the outcomes."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    root = results.ROOT if root is None else Path(root)
    outcomes = []
    for step in plan(board, only, root):
        if step.missing:
            o = Outcome(step.experiment, "skipped", f"no telemetry/{', telemetry/'.join(step.missing)}")
            log(f"{step.experiment}: skipped, {o.detail}")
            outcomes.append(o)
            continue
        result = step.notebook.parent / "results" / f"{board}.json"
        before = result.stat().st_mtime_ns if result.exists() else None
        log(f"{step.experiment}: running")
        code, text = executor(step.notebook, out_dir, board)
        (out_dir / f"{step.experiment}.log").write_text(text or "")
        if code != 0:
            tail = "\n".join((text or "").strip().splitlines()[-TAIL_LINES:])
            o = Outcome(step.experiment, "failed", f"exit {code}, log {out_dir / (step.experiment + '.log')}")
            log(f"{step.experiment}: failed\n{tail}")
        elif not result.exists() or result.stat().st_mtime_ns == before:
            o = Outcome(step.experiment, "failed", f"wrote no {result.relative_to(root)}")
            log(f"{step.experiment}: failed, {o.detail}")
        else:
            o = Outcome(step.experiment, "ok", str(result.relative_to(root)))
            log(f"{step.experiment}: ok")
        outcomes.append(o)
    return outcomes


def summary(outcomes):
    width = max((len(o.experiment) for o in outcomes), default=0)
    return "\n".join(f"{o.experiment:<{width}}  {o.status:<7}  {o.detail}" for o in outcomes)


def main(argv=None):
    ap = argparse.ArgumentParser(prog="python -m oscnb.stage1", description=__doc__.split("\n\n")[0])
    sub = ap.add_subparsers(dest="command", required=True)
    r = sub.add_parser("run", help="execute the stage 1 notebooks of a board")
    r.add_argument("board", help="a board key of the registry, oscnb/boards.py")
    r.add_argument("--out", metavar="DIR", help="where the executed notebooks go; a new scratch folder when left out")
    r.add_argument("--only", metavar="EXP", nargs="+", help="run these experiments alone, in their order")
    a = ap.parse_args(argv)
    from . import boards    # its import checks OSC_BOARD, so after the arguments are read
    if a.board not in boards.BOARDS:
        print(f"no board {a.board!r} in the registry; known: {', '.join(boards.BOARDS)}", file=sys.stderr)
        return 2
    try:
        plan(a.board, a.only)
    except ValueError as e:
        print(e, file=sys.stderr)
        return 2
    if a.out and Path(a.out).resolve().is_relative_to(results.ROOT):
        print(f"{a.out} is inside the repo; the executed notebooks go outside it", file=sys.stderr)
        return 2
    out = Path(a.out) if a.out else Path(tempfile.mkdtemp(prefix=f"stage1-{a.board}-"))
    print(f"executed notebooks go to {out}")
    outcomes = run(a.board, out, a.only)
    print()
    print(summary(outcomes))
    return 1 if any(o.status == "failed" for o in outcomes) else 0


if __name__ == "__main__":
    sys.exit(main())
