"""The stage 1 notebook runner: its order, its skips, and an execution that
writes the result in the checkout and the executed copy outside it."""
import json

import nbformat
import pytest

from oscnb import results, stage1

BOARD = "board-x"


def _notebook(root, experiment, code):
    folder = root / "stages" / "1-board" / experiment
    folder.mkdir(parents=True, exist_ok=True)
    nb = nbformat.v4.new_notebook()
    nb.cells = [nbformat.v4.new_code_cell(code)]
    nb.metadata["kernelspec"] = {"name": "python3", "display_name": "Python 3", "language": "python"}
    path = folder / f"{experiment}.ipynb"
    nbformat.write(nb, path)
    return path


def _capture(root, *names):
    for name in names:
        (root / "telemetry" / name / "capture-1").mkdir(parents=True)


def test_the_order_puts_the_scales_first_and_other_notebooks_last(tmp_path):
    for e in ("pos-coupling", "settle-gain", "sample-timing", "rest-noise", "current-scale", "terminal-chain"):
        _notebook(tmp_path, e, "")
    (tmp_path / "stages" / "1-board" / "wide-codes" / "results").mkdir(parents=True)
    assert stage1.experiments(tmp_path) == ["rest-noise", "current-scale", "terminal-chain", "sample-timing",
                                            "pos-coupling", "settle-gain"]
    assert [s.experiment for s in stage1.plan(BOARD, ["pos-coupling", "rest-noise"], tmp_path)] == [
        "rest-noise", "pos-coupling"]
    with pytest.raises(ValueError, match="wide-codes"):
        stage1.plan(BOARD, ["wide-codes"], tmp_path)


def test_a_step_without_its_capture_is_skipped(tmp_path):
    for e in ("rest-noise", "compensation"):
        _notebook(tmp_path, e, "")
    _capture(tmp_path, f"{BOARD}/rest-noise", f"mg90-c__{BOARD}/bemf-coast")
    ran = []
    outcomes = stage1.run(BOARD, tmp_path / "out", root=tmp_path, log=lambda t: None,
                          executor=lambda nb, out, board: ran.append(nb.stem) or (1, "boom"))
    assert ran == ["rest-noise"]
    assert [(o.experiment, o.status) for o in outcomes] == [("rest-noise", "failed"), ("compensation", "skipped")]
    assert outcomes[1].detail == f"no telemetry/mg90-b__{BOARD}/bemf-coast"


def test_a_run_that_writes_no_result_fails(tmp_path):
    _notebook(tmp_path, "rest-noise", "")
    _capture(tmp_path, f"{BOARD}/rest-noise")
    outcomes = stage1.run(BOARD, tmp_path / "out", root=tmp_path, log=lambda t: None,
                          executor=lambda nb, out, board: (0, ""))
    assert outcomes[0].status == "failed" and "wrote no" in outcomes[0].detail


WRITER = """import json, os, pathlib
assert pathlib.Path.cwd().name == "rest-noise"
pathlib.Path("results").mkdir(exist_ok=True)
pathlib.Path("results", os.environ["OSC_BOARD"] + ".json").write_text(json.dumps({"board": os.environ["OSC_BOARD"]}))
print("wrote")"""


def test_a_notebook_runs_from_its_folder_and_its_executed_copy_goes_to_out(tmp_path):
    root = tmp_path / "repo"
    source = _notebook(root, "rest-noise", WRITER)
    _notebook(root, "current-scale", "raise RuntimeError('a failing cell')")
    _capture(root, f"{BOARD}/rest-noise", f"{BOARD}/current-scale")
    before = source.read_bytes()
    out = tmp_path / "out"
    outcomes = stage1.run(BOARD, out, root=root, log=lambda t: None)
    assert [(o.experiment, o.status) for o in outcomes] == [("rest-noise", "ok"), ("current-scale", "failed")]
    assert json.loads((root / "stages/1-board/rest-noise/results" / f"{BOARD}.json").read_text()) == {"board": BOARD}
    assert source.read_bytes() == before
    executed = nbformat.read(out / "rest-noise.ipynb", as_version=4)
    assert executed.cells[0].outputs[0]["text"].strip() == "wrote"
    assert "a failing cell" in (out / "current-scale.log").read_text()
    assert "failed" in stage1.summary(outcomes)


def test_an_out_folder_inside_the_repo_is_refused(capsys):
    assert stage1.main(["run", "dev-v006-2A-D", "--out", str(results.ROOT / "scratch-out")]) == 2
    assert "inside the repo" in capsys.readouterr().err
    assert not (results.ROOT / "scratch-out").exists()
