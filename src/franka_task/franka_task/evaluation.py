"""Evaluation protocol shared by every method (SAC, PPO, Diffusion Policy): one episode
rollout with any `act(obs) -> action`, the per-episode record and its aggregation.
"""

from typing import TYPE_CHECKING

import numpy as np

if TYPE_CHECKING:  
    from franka_task.gym_env import FrankaPickPlaceEnv


def wilson_interval(successes, n, z=1.96):
    """ 95% Wilson score interval for a binomial rate. """
    if n == 0:
        return float("nan"), float("nan")

    p = successes / n
    denom = 1 + z**2 / n
    centre = (p + z**2 / (2 * n)) / denom
    half = z * np.sqrt(p * (1 - p) / n + z**2 / (4 * n**2)) / denom

    return float(max(0.0, centre - half)), float(min(1.0, centre + half))


def motion_metrics(ee_path, dq_path, actions, dt):
    """ Motion quality of one episode. """
    ee_path = np.asarray(ee_path, dtype=float)
    dq_path = np.asarray(dq_path, dtype=float)
    actions = np.asarray(actions, dtype=float)

    acc = np.diff(dq_path, axis=0) / dt
    jerk = np.diff(acc, axis=0) / dt
    grip_sign = np.sign(actions[:, 3]) if len(actions) else np.zeros(0)

    return {
        "duration_s": float(len(actions) * dt),
        "ee_path_length": float(np.linalg.norm(np.diff(ee_path, axis=0), axis=1).sum()),
        "joint_acc_sq_mean": float(np.mean(np.sum(acc**2, axis=1))) if len(acc) else 0.0,
        "joint_jerk_rms": float(np.sqrt(np.mean(np.sum(jerk**2, axis=1)))) if len(jerk) else 0.0,
        "action_delta_mean": (float(np.mean(np.linalg.norm(np.diff(actions[:, :3], axis=0), axis=1)))
                              if len(actions) > 1 else 0.0),
        "gripper_switches": int(np.count_nonzero(np.diff(grip_sign))),
    }


def run_episode(env: "FrankaPickPlaceEnv", act):
    """ Rolls out one episode with `act(obs) -> action`."""
    obs, info = env.reset()
    if hasattr(act, "reset"):
        act.reset()
    total_reward = 0.0
    steps = 0
    release_attempts = 0
    terminated = truncated = False
    ee_path = [np.array(env.obs_dict["ee_pos"], dtype=float)]
    dq_path = [env.joint_velocities]
    actions = []

    while not (terminated or truncated):
        action = np.asarray(act(obs), dtype=float)
        if action[3] > 0 and env.obs_dict["is_grasped"]:
            release_attempts += 1
        obs, reward, terminated, truncated, info = env.step(action)
        total_reward += float(reward)
        steps += 1
        actions.append(action)
        ee_path.append(np.array(env.obs_dict["ee_pos"], dtype=float))
        dq_path.append(env.joint_velocities)

    is_success = bool(info["is_success"])
    perturbed = bool(info["perturbed"])
    recovery_steps = (steps - info["perturb_step"]
                      if is_success and perturbed and info["perturb_step"] is not None else None)

    return {
        "return": total_reward,
        "length": steps,
        "is_success": is_success,
        "is_grasped": bool(info["is_grasped"]),
        "dropped": bool(info["dropped"]),
        "curriculum_start": bool(info["curriculum_start"]),
        "goal_side": info["goal_side"],
        "perturbed": perturbed,
        "perturb_step": info["perturb_step"],
        "recovery_steps": recovery_steps,
        "release_attempts": release_attempts,
        "min_ee_to_cube": float(info["min_ee_to_cube"]),
        "min_cube_to_goal": float(info["min_cube_to_goal"]),
        "final_cube_to_goal_xy": float(np.linalg.norm(info["cube_to_goal"][:2])),
        "ik_failures": int(info["ik_failures"]),
        "terminated": bool(terminated),
        **motion_metrics(ee_path, dq_path, actions, float(info["sim_dt_mean"])),
    }


def _over(records, key, fn):
    """ `fn` of `key` over the records that have it (and not None); nan when none do -
        lets episodes.jsonl from before a metric existed still be summarized. """
    values = [r[key] for r in records if r.get(key) is not None]
    return float(fn(values)) if values else float("nan")


def summarize(records):
    """ Aggregates episode records into the numbers worth reading.

        Placement precision and motion metrics come from successful episodes only: a failure
        runs to the step limit, which would inflate duration and path length and say nothing
        about how the method moves when it does the task.
    """
    n = len(records)
    successes = sum(r["is_success"] for r in records)
    returns = np.array([r["return"] for r in records])
    lengths = np.array([r["length"] for r in records])
    total_steps = int(lengths.sum())
    ci_low, ci_high = wilson_interval(successes, n)
    missed = [r["final_cube_to_goal_xy"] for r in records if not (r["is_success"] or r["dropped"])]
    ok = [r for r in records if r["is_success"]]

    return {
        "episodes": n,
        "total_steps": total_steps,
        "success_rate": successes / n,
        "success_ci95": [ci_low, ci_high],
        "grasp_rate": float(np.mean([r["is_grasped"] for r in records])),
        "drop_rate": float(np.mean([r["dropped"] for r in records])),
        "release_attempt_rate": float(np.mean([r["release_attempts"] > 0 for r in records])),
        "return_mean": float(returns.mean()),
        "return_std": float(returns.std()),
        "length_mean": float(lengths.mean()),
        "missed_final_xy_median": float(np.median(missed)) if missed else float("nan"),
        "ik_failure_rate": float(sum(r["ik_failures"] for r in records) / max(total_steps, 1)),
        # precision of the placement (successes)
        "place_xy_mean": _over(ok, "final_cube_to_goal_xy", np.mean),
        "place_xy_median": _over(ok, "final_cube_to_goal_xy", np.median),
        "place_xy_p95": _over(ok, "final_cube_to_goal_xy", lambda v: np.percentile(v, 95)),
        # efficiency and quality of motion (successes)
        "success_length_median": _over(ok, "length", np.median),
        "duration_s_median": _over(ok, "duration_s", np.median),
        "ee_path_length_median": _over(ok, "ee_path_length", np.median),
        "joint_jerk_rms_median": _over(ok, "joint_jerk_rms", np.median),
        "joint_acc_sq_median": _over(ok, "joint_acc_sq_mean", np.median),
        "action_delta_median": _over(ok, "action_delta_mean", np.median),
        "gripper_switches_mean": _over(ok, "gripper_switches", np.mean),
        # recovery after an L3 perturbation (perturbed successes)
        "recovery_steps_median": _over(ok, "recovery_steps", np.median),
    }


def print_summary(title, stats):
    print(f"\n=== {title} ===")
    print(f"episodes             : {stats['episodes']}  ({stats['total_steps']} steps)")
    print(f"success_rate         : {stats['success_rate']:.3f}  "
          f"(95% CI {stats['success_ci95'][0]:.3f}-{stats['success_ci95'][1]:.3f})")
    print(f"grasp_rate           : {stats['grasp_rate']:.3f}")
    print(f"drop_rate            : {stats['drop_rate']:.3f}")
    print(f"release_attempt_rate : {stats['release_attempt_rate']:.3f}")
    print(f"return               : {stats['return_mean']:.2f} +/- {stats['return_std']:.2f}")
    print(f"episode length       : {stats['length_mean']:.1f}")
    print(f"missed: final |xy|   : {stats['missed_final_xy_median']:.3f} m (median, no success, no drop)")
    print(f"ik_failure_rate      : {stats['ik_failure_rate']:.3f}")
    print("--- successes only ---")
    print(f"placement |xy|       : {stats['place_xy_mean'] * 100:.2f} cm mean, "
          f"{stats['place_xy_median'] * 100:.2f} median, {stats['place_xy_p95'] * 100:.2f} p95")
    print(f"time to success      : {stats['duration_s_median']:.2f} s "
          f"({stats['success_length_median']:.0f} steps, median)")
    print(f"EE path length       : {stats['ee_path_length_median']:.3f} m (median)")
    print(f"joint jerk rms       : {stats['joint_jerk_rms_median']:.1f} rad/s^3 (median)")
    print(f"joint acc^2 mean     : {stats['joint_acc_sq_median']:.2f} rad^2/s^4 (median)")
    print(f"action delta         : {stats['action_delta_median']:.3f} (median |a_t - a_t-1|, xyz)")
    print(f"gripper switches     : {stats['gripper_switches_mean']:.2f} (mean)")
    if not np.isnan(stats["recovery_steps_median"]):
        print(f"recovery after pert. : {stats['recovery_steps_median']:.0f} steps (median)")
