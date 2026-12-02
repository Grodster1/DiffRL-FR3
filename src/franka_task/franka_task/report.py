"""Comparison table over finished evaluations - no ROS, no Gazebo, reads files only.

Per evaluation: success, placement precision and motion quality, recomputed from
`episodes.jsonl` with the current `summarize` (so older evaluations get the newer metrics
whose inputs they recorded). Across evaluations: robustness (success relative to the same
model on the level it was trained on) and the cost of obtaining the policy, read from the
training run (SAC/PPO: env steps + time from the monitor files; DP: demonstrations + the
collection time and training time).
"""

import argparse
import csv
import json
import re
import sys
from pathlib import Path

import numpy as np

from franka_task.evaluation import summarize


def load_records(eval_dir):
    path = Path(eval_dir) / "episodes.jsonl"
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


def run_dir_of(policy_path):
    """ <run>/latest.zip, <run>/sac_final.zip, <run>/checkpoints/rl_model_*.zip, <run>/latest.pt ... """
    path = Path(policy_path)
    return path.parent.parent if path.parent.name == "checkpoints" else path.parent


def algo_of(summary, run_dir):
    if summary.get("algo"):
        return summary["algo"]
    match = re.match(r"([a-z]+)_", run_dir.name)
    return match.group(1) if match else "?"


def trained_level_of(summary, run_dir):
    if summary.get("trained_on"):
        return summary["trained_on"]
    match = re.search(r"_(L[123])_", run_dir.name + "_")
    return match.group(1) if match else None



def _read_monitor(path):
    """ SB3 monitor: a '#{json}' header with t_start, then rows with `l` (length) and
        `t` (seconds since t_start at the end of the episode). """
    with open(path) as f:
        header = json.loads(f.readline()[1:])
        rows = [(int(r["l"]), float(r["t"])) for r in csv.DictReader(f)]
    return header["t_start"], rows


def rl_train_time_s(run_dir, num_timesteps):

    monitors = sorted((_read_monitor(p) for p in Path(run_dir).glob("*monitor.csv")),
                      key=lambda m: m[0])
    if not monitors:
        return None

    steps, total = 0, 0.0
    for _, rows in monitors:
        elapsed = 0.0
        for length, t in rows:
            steps += length
            elapsed = t
            if steps >= num_timesteps:
                return total + elapsed
        total += elapsed
    return total


def _demo_summary(demo_dir, root):
    path = root / demo_dir / "summary.json"
    if not path.exists():
        return None
    with open(path) as f:
        return json.load(f)


def dp_cost(run_dir, checkpoint_path, epoch, root):

    run_dir = root / run_dir
    with open(run_dir / "config.json") as f:
        config = json.load(f)

    demos = steps = 0
    collect_s = 0.0
    for demo_dir in config["args"]["demos"]:
        demo = _demo_summary(demo_dir, root)
        if demo is None:
            collect_s = float("nan")
            continue
        demos += demo.get("demos_collected", demo["episodes"])
        steps += demo["total_steps"]
        collect_s += demo["total_steps"] / demo["fps"] if demo.get("fps") else float("nan")

    train_s, estimated = None, False
    metrics = run_dir / "metrics.csv"
    if metrics.exists():
        with open(metrics) as f:
            for row in csv.DictReader(f):
                if int(row["epoch"]) == epoch and row.get("wall_time_s"):
                    train_s = float(row["wall_time_s"])
    if train_s is None:
        ckpt = root / checkpoint_path
        if ckpt.exists():
            train_s = ckpt.stat().st_mtime - (run_dir / "config.json").stat().st_mtime
            estimated = True

    return {"demos": demos, "demo_steps": steps, "collect_s": collect_s,
            "train_s": train_s, "train_time_estimated": estimated}


def build_row(eval_dir, root):
    eval_dir = Path(eval_dir)
    with open(eval_dir / "summary.json") as f:
        summary = json.load(f)
    records = load_records(eval_dir)
    if not records:
        raise ValueError("episodes.jsonl is empty")

    records = [r for r in records if not r.get("curriculum_start", False)]
    stats = summarize(records)

    policy_path = summary.get("model") or summary["checkpoint"]
    run_dir = run_dir_of(policy_path)
    algo = algo_of(summary, run_dir)

    row = {
        "eval": eval_dir.name,
        "algo": algo,
        "run": run_dir.name,
        "trained_on": trained_level_of(summary, run_dir),
        "level": summary["level"],
        "perturbation": summary.get("perturbation"),
        "mode": summary.get("mode", "deterministic"),
        **stats,
    }

    if algo == "dp":
        row["policy_id"] = f"{run_dir}@epoch{summary['epoch']}"
        row["grad_steps"] = summary.get("step")
        row.update(dp_cost(run_dir, policy_path, summary["epoch"], root))
    else:
        row["policy_id"] = f"{run_dir}@{summary['num_timesteps']}"
        row["env_steps"] = summary["num_timesteps"]
        row["train_s"] = rl_train_time_s(root / run_dir, summary["num_timesteps"])
        row["train_time_estimated"] = False
    return row


def add_relative_success(rows):
    """ Robustness: success over the success of the same policy evaluated on its training
        level without perturbation (latest such evaluation). """
    def is_baseline(row):
        return row["level"] == row["trained_on"] and not row["perturbation"]

    baselines = {}
    for row in sorted(rows, key=lambda r: r["eval"]):
        if is_baseline(row) and row["mode"] == "deterministic":
            baselines[row["policy_id"]] = row
    for row in rows:
        base = baselines.get(row["policy_id"])
        if is_baseline(row) or base is None or base["success_rate"] == 0:
            row["relative_success"] = float("nan")
        else:
            row["relative_success"] = row["success_rate"] / base["success_rate"]



def _f(x, fmt):
    return "-" if x is None or (isinstance(x, float) and np.isnan(x)) else format(x, fmt)


def _hours(seconds, estimated=False):
    if seconds is None or np.isnan(seconds):
        return "-"
    return f"{'~' if estimated else ''}{seconds / 3600:.1f} h"


def _data(row):
    if row["algo"] == "dp":
        collect = row["collect_s"]
        collect = "" if np.isnan(collect) else f", {collect / 60:.1f} min"
        return f"{row['demos']} demos / {row['demo_steps']} steps{collect}"
    return f"{row['env_steps'] / 1e6:.2f}M steps"


COLUMNS = ["evaluation", "method", "trained on", "test", "n", "success [95% CI]", "relative SR",
           "placement xy mean / p95 [cm]", "time [s]", "EE path [m]", "jerk rms",
           "delta_a", "gripper switches", "recovery [steps]", "data", "training time"]


def markdown_row(row):
    level = row["level"] + (f" {row['perturbation']}" if row["perturbation"] else "")
    lo, hi = row["success_ci95"]
    return [
        row["eval"],
        row["algo"].upper() + ("" if row["mode"] == "deterministic" else f" ({row['mode']})"),
        row["trained_on"] or "?",
        level,
        str(row["episodes"]),
        f"{row['success_rate']:.2f} [{lo:.2f}-{hi:.2f}]",
        _f(row["relative_success"], ".2f"),
        f"{_f(row['place_xy_mean'] * 100, '.2f')} / {_f(row['place_xy_p95'] * 100, '.2f')}",
        _f(row["duration_s_median"], ".1f"),
        _f(row["ee_path_length_median"], ".2f"),
        _f(row["joint_jerk_rms_median"], ".1f"),
        _f(row["action_delta_median"], ".3f"),
        _f(row["gripper_switches_mean"], ".1f"),
        _f(row["recovery_steps_median"], ".0f"),
        _data(row),
        _hours(row["train_s"], row["train_time_estimated"]),
    ]


def print_markdown(rows, out=sys.stdout):
    print("| " + " | ".join(COLUMNS) + " |", file=out)
    print("|" + "---|" * len(COLUMNS), file=out)
    for row in rows:
        print("| " + " | ".join(markdown_row(row)) + " |", file=out)
    print("\nMotion and placement metrics from successful episodes (medians); `-` = no data "
          "(evaluation predates the metric, or zero successes). `~` = training time estimated "
          "from file timestamps.", file=out)


def write_csv(rows, path):
    flat = []
    for row in rows:
        r = dict(row)
        r["success_ci95_low"], r["success_ci95_high"] = r.pop("success_ci95")
        flat.append(r)
    fields = sorted({k for r in flat for k in r})
    with open(path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields)
        writer.writeheader()
        writer.writerows(flat)


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description="Comparison table over evaluation directories")
    parser.add_argument("evals", nargs="+", help="evaluation/<dir> with summary.json + episodes.jsonl")
    parser.add_argument("--root", default=".",
                        help="directory the paths in summary.json are relative to (default: cwd, /ws in the container)")
    parser.add_argument("--csv", help="also write every metric to this CSV")
    return parser.parse_args(argv)


def eval_report(argv=None):
    args = parse_args(argv)
    root = Path(args.root)

    rows = []
    for eval_dir in args.evals:
        try:
            rows.append(build_row(eval_dir, root))
        except (FileNotFoundError, ValueError, KeyError) as e:
            print(f"skipping {eval_dir}: {e}", file=sys.stderr)
    if not rows:
        raise SystemExit("no evaluation could be read")

    add_relative_success(rows)
    print_markdown(rows)
    if args.csv:
        write_csv(rows, args.csv)
        print(f"\nCSV: {args.csv}")


if __name__ == "__main__":
    eval_report()
