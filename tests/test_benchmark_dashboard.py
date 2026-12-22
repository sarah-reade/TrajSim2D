import json
import runpy
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

pytest.importorskip("launch")
MoveitClient = pytest.importorskip("trajsim2d_ros.auto_node").MoveitClient
root = Path(__file__).resolve().parents[1]
Dashboard = runpy.run_path(str(
    root / "trajsim2d_ros/launch/trajsim2d_moveit_benchmark_parallel.launch.py"
))["Dashboard"]


def snapshot(path):
    return json.loads(path.read_text().split(" = ", 1)[1].rstrip(";"))


def test_dashboard_lifecycle(tmp_path):
    config = tmp_path / "benchmark.yaml"
    job = dict(environments=["world.canvas"], planners={"ompl": ["RRT"]})
    custom = tmp_path / "custom planner.yaml"
    board = Dashboard(tmp_path, config, [job, dict(job, planner_config_file=str(custom)), job],
                      4, 2, 30)
    context = SimpleNamespace(is_shutdown=False)
    assert board.page.is_file()
    assert board.rows[0]["parameters"].endswith("/motion_planners.yaml")
    assert board.rows[1]["parameters"] == custom.as_uri()
    assert board.rows[2]["state"] == "Queued"
    for i in range(3):
        board.started(i, None, context)
    board.progress_path(0).write_text('progress[document.currentScript.dataset.index] = {"done": 2};')
    board.progress_path(1).unlink()
    board.finished(0, 0)
    board.finished(1, 7)
    board.shutdown(None, context)
    rows = snapshot(tmp_path / "jobs.js")["jobs"]
    embedded = board.page.read_text().split("progress} = ", 1)[1].split(";\n", 1)[0]
    data = json.loads(embedded)
    assert data["benchmark"]["jobs"] == rows
    assert data["progress"] == [{"done": 2}, {}, {}]
    assert [row["state"] for row in rows] == ["Finished", "Failed", "Stopped"]
    assert [row["domain"] for row in rows] == [4, 5, 6]
    assert all(row["end"] >= row["start"] for row in rows)


@pytest.mark.parametrize(
    "run_until_success, outcomes, loops, skipped",
    [
        (False, [True, False] + [True] * 6, [1, 2] * 4, 0),
        (True, [True, False, True, False, False, True], [1, 1, 2, 1, 2, 1], 2),
    ],
)
def test_attempt_reporting(tmp_path, monkeypatch, run_until_success, outcomes, loops, skipped):
    path = tmp_path / "job-0.js"
    monkeypatch.setenv("TRAJSIM_PROGRESS_FILE", str(path))
    client = Mock(environments=["a", "b"], planners={"ompl": ["RRT", "PRM"]}, repeats=2,
                  run_until_success=run_until_success)
    client.results_folder = str(tmp_path / "test results")
    client.generate_folder = MoveitClient.generate_folder.__get__(client)
    client._report = MoveitClient._report.__get__(client)
    attempts = []

    def plan(request, folder):
        attempts.append(snapshot(path))
        return SimpleNamespace(result=outcomes[len(attempts) - 1])

    client.send_moveit_goal.side_effect = plan
    MoveitClient.main(client)
    assert [p["loop"] for p in attempts] == loops
    assert [p["done"] for p in attempts] == list(range(len(outcomes)))
    assert all(p["end"] is None for p in attempts)
    last = snapshot(path)
    root_uri = (tmp_path / "test results").as_uri() + "/"
    assert last["results_root"] == root_uri
    assert attempts[0]["results"] == root_uri + "_a/RRT/"
    assert last["results"] == root_uri + "_b/PRM/"
    assert last["done"] == len(outcomes) and last["unsuccessful"] == outcomes.count(False)
    assert last["skipped"] == skipped
    assert last["end"] >= last["start"]
