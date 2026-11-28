"""Tests for `report.py` - the comparison table reads only files, so everything here is synthetic."""

import json
import os

import numpy as np
import pytest

from franka_task.report import add_relative_success, build_row, dp_cost, rl_train_time_s


def _monitor(path, t_start, rows):
    with open(path, "w") as f:
        f.write("#" + json.dumps({"t_start": t_start, "env_id": "None"}) + "\n")
        f.write("r,l,t,is_success\n")
        for length, t in rows:
            f.write(f"-1.0,{length},{t},False\n")


def test_rl_train_time_sums_restarts_in_start_order(tmp_path):
    _monitor(tmp_path / "monitor.csv", 100.0, [(100, 10.0), (100, 20.0)])
    _monitor(tmp_path / "resume1.monitor.csv", 500.0, [(100, 5.0), (100, 12.0)])
    assert rl_train_time_s(tmp_path, 400) == pytest.approx(32.0)


def test_rl_train_time_stops_at_the_evaluated_checkpoint(tmp_path):
    _monitor(tmp_path / "monitor.csv", 100.0, [(100, 10.0), (100, 20.0)])
    _monitor(tmp_path / "resume1.monitor.csv", 500.0, [(100, 5.0), (100, 12.0)])
    assert rl_train_time_s(tmp_path, 250) == pytest.approx(25.0)


def test_rl_train_time_without_a_monitor_is_none(tmp_path):
    assert rl_train_time_s(tmp_path, 100) is None


def _dp_run(root, with_wall_time):
    demo = root / "data/demos/demo_L2"
    demo.mkdir(parents=True)
    (demo / "summary.json").write_text(json.dumps(
        {"episodes": 100, "demos_collected": 100, "total_steps": 10000, "fps": 40.0}))
    run = root / "data/runs/dp_L2_seed0_x"
    (run / "checkpoints").mkdir(parents=True)
    (run / "config.json").write_text(json.dumps({"args": {"demos": ["data/demos/demo_L2"], "level": "L2"}}))
    header = "epoch,step,train_loss,val_loss,lr" + (",wall_time_s" if with_wall_time else "")
    lines = [header] + [f"{e},{35 * e},0.1,0.1,1e-4" + (f",{60.0 * e}" if with_wall_time else "")
                        for e in (1, 2, 3)]
    (run / "metrics.csv").write_text("\n".join(lines) + "\n")
    ckpt = run / "checkpoints/epoch_0002.pt"
    ckpt.write_bytes(b"")
    start = (run / "config.json").stat().st_mtime
    os.utime(ckpt, (start + 3600, start + 3600))
    return "data/runs/dp_L2_seed0_x", "data/runs/dp_L2_seed0_x/checkpoints/epoch_0002.pt"


def test_dp_cost_reads_demos_and_the_logged_training_time(tmp_path):
    run, ckpt = _dp_run(tmp_path, with_wall_time=True)
    cost = dp_cost(run, ckpt, epoch=2, root=tmp_path)
    assert cost["demos"] == 100 and cost["demo_steps"] == 10000
    assert cost["collect_s"] == pytest.approx(250.0)
    assert cost["train_s"] == pytest.approx(120.0) and not cost["train_time_estimated"]


def test_dp_cost_falls_back_to_file_times_for_old_runs(tmp_path):
    run, ckpt = _dp_run(tmp_path, with_wall_time=False)
    cost = dp_cost(run, ckpt, epoch=2, root=tmp_path)
    assert cost["train_s"] == pytest.approx(3600.0) and cost["train_time_estimated"]


def _row(eval_name, level, perturbation, success_rate, policy="sac_L2@1500000", trained_on="L2"):
    return {"eval": eval_name, "level": level, "perturbation": perturbation, "mode": "deterministic",
            "trained_on": trained_on, "policy_id": policy, "success_rate": success_rate}


def test_relative_success_compares_with_the_training_level_of_the_same_policy():
    rows = [_row("a", "L2", None, 0.98), _row("b", "L3", "displace", 0.49),
            _row("c", "L3", "goal_switch", 0.5, policy="other@1")]
    add_relative_success(rows)
    assert np.isnan(rows[0]["relative_success"])       # the baseline itself
    assert rows[1]["relative_success"] == pytest.approx(0.5)
    assert np.isnan(rows[2]["relative_success"])       # no baseline for that policy


def test_build_row_recomputes_from_episodes(tmp_path):
    eval_dir = tmp_path / "evaluation/sac_eval"
    eval_dir.mkdir(parents=True)
    (eval_dir / "summary.json").write_text(json.dumps(
        {"model": "data/runs/sac_L2_seed0_x/sac_final.zip", "num_timesteps": 300,
         "level": "L2", "mode": "deterministic"}))
    rec = {"return": -10.0, "length": 50, "is_success": True, "is_grasped": True, "dropped": False,
           "release_attempts": 1, "final_cube_to_goal_xy": 0.02, "ik_failures": 0,
           "curriculum_start": False}
    (eval_dir / "episodes.jsonl").write_text(json.dumps(rec) + "\n" + json.dumps(rec) + "\n")
    run = tmp_path / "data/runs/sac_L2_seed0_x"
    run.mkdir(parents=True)
    _monitor(run / "monitor.csv", 0.0, [(300, 42.0)])

    row = build_row(eval_dir, tmp_path)
    assert row["algo"] == "sac" and row["trained_on"] == "L2"
    assert row["place_xy_mean"] == pytest.approx(0.02)
    assert row["env_steps"] == 300 and row["train_s"] == pytest.approx(42.0)
