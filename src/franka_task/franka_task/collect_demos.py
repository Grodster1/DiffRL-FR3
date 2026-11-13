import argparse
import json
import time
from collections import Counter
from datetime import datetime
from pathlib import Path

import numpy as np

import franka_task.config as cfg
from franka_task.expert import (CORRECTION_BUDGET, POS_TOL, ScriptedExpert, sample_place_offset,
                                worst_case_steps)
from franka_task.gym_env import FrankaPickPlaceEnv, level_tag

CUBE_HALF = 0.025   # [W] cube side 0.05


def check_place_error(rate, radius_range):
    """ The wrong spot must still be on the goal table (cube fully on it) and far
        enough from the goal for the correction to start. """
    lo, hi = radius_range
    if not 0.0 <= rate <= 1.0:
        raise ValueError(f"--place-error-rate must be in [0, 1], got {rate}")
    if not POS_TOL < lo <= hi:
        raise ValueError(f"--place-error-range needs {POS_TOL} < min <= max, got {lo} {hi}")
    if hi + CUBE_HALF >= cfg.GOAL_TABLE_BOUND:
        raise ValueError(f"--place-error-range max {hi} puts the cube off the goal table "
                         f"(needs < {cfg.GOAL_TABLE_BOUND - CUBE_HALF:.3f})")


def place_error_rng(seed, attempt):
    """ One stream per attempt: the offset of an episode does not depend on how many
        episodes ran before it, and scenes stay the same as without place errors. """
    return np.random.default_rng([seed, attempt, cfg.PLACE_ERROR_RNG_STREAM])


def episode_limit(perturbation, place_error):
    """ Env step limit for collection. A corrective episode gets the correction budget
        on top, so a stuck correction still names its phase instead of being truncated. """
    limit = FrankaPickPlaceEnv._default_max_episode_steps(perturbation)
    return limit + CORRECTION_BUDGET if place_error else limit


def parse_args(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('--level', type=str, default='L1', choices=['L1', 'L2', 'L3'],
                        help="Difficulty level (default: 'L1')")
    parser.add_argument('--perturbation', type=str, default=None, choices=cfg.PERTURBATIONS,
                        help="L3 perturbation type (default: None - required for L3)")
    parser.add_argument('--seed', type=int, default=0,
                        help="Random seed (default: 0)")
    parser.add_argument('--episodes', type=int, default=100,
                        help="Number of successfully collected episodes (default: 100)")
    parser.add_argument('--max-attempts', type=int, default=200,
                        help="Number of maximum attemtps (default: 200)")
    parser.add_argument('--output', type=str, default='data/demos',
                        help="Root dir for run outputs (default: data/demos)")
    parser.add_argument('--save', action='store_true',
                        help="Write successful episodes to disk (default: off)")
    parser.add_argument('--verbose', action='store_true',
                        help="Per-step phase trace (default: off)")
    parser.add_argument('--place-error-rate', type=float, default=0.0,
                        help="Fraction of episodes in which the expert first puts the cube down "
                             "off target and then corrects it (default: 0.0)")
    parser.add_argument('--place-error-range', type=float, nargs=2, default=[0.03, 0.06],
                        metavar=('MIN', 'MAX'),
                        help="Radius [m] of the deliberate placement error (default: 0.03 0.06)")

    args = parser.parse_args(argv)
    FrankaPickPlaceEnv._check_perturbation(args.level, args.perturbation)
    try:
        check_place_error(args.place_error_rate, args.place_error_range)
    except ValueError as e:
        parser.error(str(e))

    return args

def run_episode(env:FrankaPickPlaceEnv, expert:ScriptedExpert, seed, verbose=False):
    """ Rolls out one episode of actions performed by expert.
        Returns the episode record built from the terminal info dict. """
    obs, info = env.reset(seed=seed)
    expert.reset()
    obs_buf = [obs] # T+1 - due to final observation which is not doable
    act_buf, rew_buf = [], [] # T
    total_reward = 0.0
    terminated = truncated = False

    valid_buf = [] # T - False where the action aims at the deliberately wrong spot

    while not (terminated or truncated):
        phase = expert.phase
        action = expert.act(env.obs_dict)
        obs, reward, terminated, truncated, info = env.step(action)

        act_buf.append(action)
        valid_buf.append(expert.label_valid)
        rew_buf.append(reward)
        obs_buf.append(obs)
        total_reward += float(reward)
        if verbose:
            d = np.linalg.norm(env.obs_dict["ee_to_cube"])
            mark = " " if expert.label_valid else "*"
            print(f"  {len(act_buf):3d}{mark}{phase:<15} "
                  f"|ee-cube|={d:.3f} grip={env.obs_dict['gripper']:.3f} "
                  f"a=[{action[0]:+.2f} {action[1]:+.2f} {action[2]:+.2f} {action[3]:+.1f}]")

        if expert.failed:
            break

    label_valid = np.asarray(valid_buf, dtype=bool)
    traj = {
        "obs": np.asarray(obs_buf, dtype=np.float32),
        "action": np.asarray(act_buf, dtype=np.float32),
        "reward": np.asarray(rew_buf, dtype=np.float32),
        "goal_pos": np.asarray(env.goal_pos, dtype=np.float32),
        "label_valid": label_valid,
    }
    offset = expert.place_offset
        
    record = {
        "return": total_reward,
        "length": len(act_buf),
        "is_success": bool(info["is_success"]),
        "is_grasped": bool(info["is_grasped"]),
        "dropped": bool(info["dropped"]),
        "min_ee_to_cube": float(info["min_ee_to_cube"]),
        "ik_failures": int(info["ik_failures"]),
        "sim_dt_mean": float(info["sim_dt_mean"]),
        "sim_dt_max": float(info["sim_dt_max"]),
        "terminated": bool(terminated),
        "expert_failed": bool(expert.failed),
        "failure_phase": expert.failure_phase,
        "expert_replans": expert.replans,
        "perturbed": bool(info["perturbed"]),
        "perturb_step": info["perturb_step"],
        "place_offset": None if offset is None else [float(v) for v in offset[:2]],
        "corrected": bool(expert.correcting),
        "correction_steps": int(expert.correction_steps),
        "label_valid_frac": float(label_valid.mean()) if label_valid.size else 1.0,
    }

    return record, traj


def _rate(records, key):
    """ Mean of a boolean field, None for an empty group (JSON has no NaN). """
    return float(np.mean([r[key] for r in records])) if records else None


def summarize_place_errors(records):
    """ Clean vs corrective episodes reported apart: a failing correction must not
        hide behind the clean episodes' success rate. """
    with_error = [r for r in records if r.get("place_offset") is not None]
    clean = [r for r in records if r.get("place_offset") is None]
    corrected = [r for r in with_error if r["corrected"]]
    return {
        "place_error_fraction": len(with_error) / len(records),
        "success_rate_clean": _rate(clean, "is_success"),
        "success_rate_place_error": _rate(with_error, "is_success"),
        "correction_reached_rate": _rate(with_error, "corrected"),
        "correction_steps_mean": (float(np.mean([r["correction_steps"] for r in corrected]))
                                  if corrected else None),
        "label_valid_frac_mean": float(np.mean([r["label_valid_frac"] for r in records])),
    }


def summarize(records, wall_time):
    """ Aggregates episode records into the numbers worth reading. """
    returns = np.array([r["return"] for r in records])
    lengths = np.array([r["length"] for r in records])
    min_dists = np.array([r["min_ee_to_cube"] for r in records])
    ik_failures = np.array([r["ik_failures"] for r in records])
    expert_failures = sum(r["expert_failed"] for r in records)
    failure_phases = Counter(r["failure_phase"] for r in records if r["expert_failed"])
    total_steps = int(lengths.sum())

    return {
        **summarize_place_errors(records),
        "episodes": len(records),
        "total_steps": total_steps,
        "fps": total_steps / wall_time if wall_time > 0 else float("nan"),
        "success_rate": float(np.mean([r["is_success"] for r in records])),
        "grasp_rate": float(np.mean([r["is_grasped"] for r in records])),
        "drop_rate": float(np.mean([r["dropped"] for r in records])),
        "expert_failure_rate": float(expert_failures / len(records)),
        "perturbed_rate": float(np.mean([r["perturbed"] for r in records])),
        "replan_rate": float(np.mean([r["expert_replans"] > 0 for r in records])),
        "failure_phases": dict(failure_phases.most_common()),
        "return_mean": float(returns.mean()),
        "return_std": float(returns.std()),
        "return_max": float(returns.max()),
        "length_mean": float(lengths.mean()),
        "min_ee_to_cube_best": float(min_dists.min()),
        "min_ee_to_cube_p10": float(np.percentile(min_dists, 10)),
        "min_ee_to_cube_median": float(np.median(min_dists)),
        "ik_failure_rate": float(ik_failures.sum() / max(total_steps, 1)),
        "sim_dt_mean": float(np.mean([r["sim_dt_mean"] for r in records])),
        "sim_dt_max": float(np.max([r["sim_dt_max"] for r in records])),
    }
    
def save_episodes(run_dir, index, traj):
    """ Saves episodes in .npz format with traj unpacking """
    np.savez_compressed(run_dir / f"ep_{index:04d}.npz", **traj)
    
def print_summary(stats, grasp_dist_thresh, dt):
    print("\n=== expert-driven actions ===")
    print(f"attempts            : {stats['episodes']}  ({stats['total_steps']} steps, "
          f"{stats['fps']:.1f} FPS)")
    print(f"demos collected     : {stats['demos_collected']}")
    print(f"success_rate        : {stats['success_rate']:.3f}")
    print(f"grasp_rate          : {stats['grasp_rate']:.3f}")
    print(f"drop_rate           : {stats['drop_rate']:.3f}")
    print(f"return              : {stats['return_mean']:.2f} +/- {stats['return_std']:.2f} "
          f"(best {stats['return_max']:.2f})")
    print(f"episode length      : {stats['length_mean']:.1f}")
    print(f"min |ee-cube| best  : {stats['min_ee_to_cube_best']:.3f} m "
          f"(grasp needs < {grasp_dist_thresh:.3f})")
    print(f"min |ee-cube| p10   : {stats['min_ee_to_cube_p10']:.3f} m")
    print(f"min |ee-cube| median: {stats['min_ee_to_cube_median']:.3f} m")
    print(f"ik_failure_rate     : {stats['ik_failure_rate']:.3f}")
    print(f"sim dt mean/max     : {stats['sim_dt_mean']*1e3:.1f} / {stats['sim_dt_max']*1e3:.1f} ms "
          f"(nominal {dt*1e3:.0f})")
    print(f"expert_failure_rate : {stats['expert_failure_rate']:.3f}")
    print(f"perturbed_rate      : {stats['perturbed_rate']:.3f}")
    print(f"replan_rate         : {stats['replan_rate']:.3f}")
    if stats["failure_phases"]:
        breakdown = "  ".join(f"{phase}={n}" for phase, n in stats["failure_phases"].items())
        print(f"  gave up in        : {breakdown}")
    if stats["place_error_fraction"] > 0:
        fmt = lambda v, spec: "-" if v is None else format(v, spec)
        print(f"place_error_fraction: {stats['place_error_fraction']:.3f}")
        print(f"success clean/error : {fmt(stats['success_rate_clean'], '.3f')} / "
              f"{fmt(stats['success_rate_place_error'], '.3f')}")
        print(f"correction reached  : {fmt(stats['correction_reached_rate'], '.3f')} "
              f"(mean {fmt(stats['correction_steps_mean'], '.1f')} steps)")
        print(f"label_valid frac    : {stats['label_valid_frac_mean']:.3f}")

def collect_demos():
    args = parse_args()
    
    run_name = f"demo_{level_tag(args.level, args.perturbation)}_seed{args.seed}_{datetime.now():%Y%m%d_%H%M}"
    run_dir = Path(args.output) / run_name
    run_dir.mkdir(parents=True, exist_ok=True)
    
    place_error = args.place_error_rate > 0
    max_episode_steps = episode_limit(args.perturbation, place_error)
    env = FrankaPickPlaceEnv(level=args.level, perturbation=args.perturbation,
                             max_episode_steps=max_episode_steps)
    expert = ScriptedExpert()

    # The expert's phase budgets must run out before the env truncates, otherwise
    # a stuck episode reports "out of time" instead of naming the phase it hung in.
    budget = worst_case_steps(place_error)
    assert budget < env.max_episode_steps, (
        f"phase budgets ({budget}) leave no room for SETTLE within "
        f"max_episode_steps={env.max_episode_steps}"
    )

    records = []
    n_success = attempts = 0
    start = time.monotonic()
    try:
        with open(run_dir / "episodes.jsonl", "w") as f:
            while n_success < args.episodes and attempts < args.max_attempts:
                expert.place_offset = sample_place_offset(place_error_rng(args.seed, attempts), args.place_error_rate, args.place_error_range)
                record, traj = run_episode(env, expert, args.seed + attempts, args.verbose)
                attempts += 1
                records.append(record)
                f.write(json.dumps(record) + "\n")
                f.flush()
                
                if record["is_success"]:
                    if args.save:
                        save_episodes(run_dir, n_success, traj)
                    n_success += 1
                    
                print(f"[{attempts}] success={int(record['is_success'])} "
                      f"len={record['length']:3d} "
                      f"pert={int(record['perturbed'])} "
                      f"err={int(record['place_offset'] is not None)} "
                      f"phase={record['failure_phase'] or '-'} "
                      f"({n_success}/{args.episodes} collected)")
    finally:
        env.close()
    
    if not records:
        return

    stats = summarize(records, time.monotonic() - start)
    stats["level"] = args.level
    stats["perturbation"] = args.perturbation
    stats["seed"] = args.seed
    stats["attempts"] = attempts
    stats["demos_collected"] = n_success
    stats["saved_to_disk"] = bool(args.save)
    
    meta = {
        "level": args.level,
        "perturbation": args.perturbation,
        "seed": args.seed,
        "dt": env.dt,
        "action_scale": cfg.ACTION_SCALE,
        "obs_dim": cfg.OBS_DIM,
        "obs_layout": ["ee_pos(3)", "ee_rot6d(6)", "gripper(1)",
                       "ee_to_cube(3)", "cube_to_goal(3)", "is_grasped(1)"],
        "rel_scale": cfg.REL_SCALE.tolist(),
        "workspace_box": cfg.WORKSPACE_BOX.tolist(),
        "gripper_range": list(cfg.GRIPPER_RANGE),
        "n_episodes": n_success,
        "attempts": attempts,
        "max_episode_steps": env.max_episode_steps,
        "place_error_rate": args.place_error_rate,
        "place_error_range": list(args.place_error_range),
        "has_label_mask": True,
    }
    
    with open(run_dir / "summary.json", "w") as f:
        json.dump(stats, f, indent=2)
        
    with open(run_dir / "meta.json", "w") as f:
        json.dump(meta, f, indent=2)
        
    print_summary(stats, cfg.GRASP_DIST_THRESH, env.dt)
    print(f"\nwritten to {run_dir}")
                
if __name__ == "__main__":
    collect_demos()
    