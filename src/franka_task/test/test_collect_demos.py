"""Tests for `collect_demos.py` - no Gazebo. run_episode is driven by a kinematic fake env."""

import numpy as np
import pytest

import franka_task.config as cfg
from franka_task.collect_demos import (check_place_error, episode_limit, parse_args,
                                       place_error_rng, run_episode, summarize_place_errors)
from franka_task.expert import CORRECTION_BUDGET, ScriptedExpert, sample_place_offset


class KinematicEnv:
    """ Ideal tracking: the EE moves by the commanded delta, the cube sticks to a closed
        gripper at the EE and falls onto the table when it opens. Success as in the env:
        released, on the table, within SUCCESS_XY_TOL of the goal. """

    def __init__(self, cube=cfg.CUBE_POS_DEFAULT, goal=cfg.GOAL_LEFT, max_episode_steps=250):
        self.cube0 = np.array(cube, dtype=float)
        self.goal_pos = np.array(goal, dtype=float)
        self.max_episode_steps = max_episode_steps

    def reset(self, seed=None):
        self.ee = np.array([0.3, 0.0, 0.6])
        self.cube = self.cube0.copy()
        self.grasped = False
        self.steps = 0
        return self._obs(), {}

    @property
    def obs_dict(self):
        return {"ee_pos": self.ee.copy(), "ee_to_cube": self.cube - self.ee,
                "cube_to_goal": self.goal_pos - self.cube,
                "gripper": 0.05 if self.grasped else 0.08}

    def _obs(self):
        return np.concatenate([self.ee, self.cube, [float(self.grasped)]]).astype(np.float32)

    def step(self, action):
        self.steps += 1
        self.ee = self.ee + np.asarray(action[:3], dtype=float) * cfg.ACTION_SCALE
        self.ee[2] = max(self.ee[2], cfg.CUBE_POS_DEFAULT[2])
        if action[3] < 0 and np.linalg.norm(self.ee - self.cube) < 0.02:
            self.grasped = True
        elif action[3] > 0:
            self.grasped = False
        if self.grasped:
            self.cube = self.ee.copy()
        else:
            self.cube[2] = cfg.CUBE_POS_DEFAULT[2]
        success = (not self.grasped and
                   np.linalg.norm(self.cube[:2] - self.goal_pos[:2]) < cfg.SUCCESS_XY_TOL)
        truncated = self.steps >= self.max_episode_steps
        info = {"is_success": success, "is_grasped": self.grasped, "dropped": False,
                "min_ee_to_cube": 0.0, "ik_failures": 0, "sim_dt_mean": 0.05,
                "sim_dt_max": 0.05, "perturbed": False, "perturb_step": None}
        return self._obs(), 0.0, success, truncated, info


OFFSET = np.array([0.05, 0.0, 0.0])


def test_clean_episode_has_an_all_valid_mask():
    record, traj = run_episode(KinematicEnv(), ScriptedExpert(), seed=0)

    assert record["is_success"]
    assert record["place_offset"] is None
    assert not record["corrected"]
    assert traj["label_valid"].all()
    assert record["label_valid_frac"] == 1.0


def test_corrective_episode_succeeds_and_masks_only_the_mistake():
    record, traj = run_episode(KinematicEnv(), ScriptedExpert(place_offset=OFFSET), seed=0)

    assert record["is_success"]
    assert record["corrected"]
    assert record["correction_steps"] > 0
    assert record["place_offset"] == pytest.approx([0.05, 0.0])
    mask = traj["label_valid"]
    assert len(mask) == len(traj["action"]) == len(traj["obs"]) - 1
    assert mask.dtype == bool
    assert 0 < (~mask).sum() < len(mask)
    first_invalid = int(np.argmin(mask))
    last_invalid = len(mask) - 1 - int(np.argmin(mask[::-1]))
    assert mask[first_invalid:last_invalid + 1].sum() == 0     # one contiguous block
    assert record["label_valid_frac"] == pytest.approx(mask.mean())


def test_corrective_episode_ends_closer_to_the_goal_than_the_offset():
    env = KinematicEnv()
    run_episode(env, ScriptedExpert(place_offset=OFFSET), seed=0)

    assert np.linalg.norm(env.cube[:2] - env.goal_pos[:2]) < 0.01


def test_place_error_rng_is_reproducible_per_attempt():
    a = sample_place_offset(place_error_rng(0, 7), 1.0, (0.03, 0.06))
    b = sample_place_offset(place_error_rng(0, 7), 1.0, (0.03, 0.06))
    np.testing.assert_array_equal(a, b)


def test_place_error_rng_differs_between_attempts_and_seeds():
    draws = {tuple(sample_place_offset(place_error_rng(s, k), 1.0, (0.03, 0.06)))
             for s in (0, 1) for k in range(5)}
    assert len(draws) == 10


def test_place_error_rng_is_apart_from_the_perturbation_stream():
    """ Same (seed) as the env's perturbation RNG would correlate offsets with L3 jitter. """
    ours = place_error_rng(0, 0).random(5)
    perturb = np.random.default_rng([0, cfg.PERTURB_RNG_STREAM]).random(5)
    assert not np.allclose(ours, perturb)


@pytest.mark.parametrize("rate, radius", [(0.3, (0.03, 0.06)), (0.0, (0.03, 0.06)),
                                          (1.0, (0.02, 0.09))])
def test_check_place_error_accepts_sane_values(rate, radius):
    check_place_error(rate, radius)


@pytest.mark.parametrize("rate, radius", [
    (-0.1, (0.03, 0.06)), (1.5, (0.03, 0.06)),   # not a fraction
    (0.3, (0.06, 0.03)),                         # min > max
    (0.3, (0.005, 0.06)),                        # inside POS_TOL: PLACE would release at once
    (0.3, (0.03, 0.10)),                         # cube hangs over the goal table edge
])
def test_check_place_error_rejects(rate, radius):
    with pytest.raises(ValueError):
        check_place_error(rate, radius)


def test_parse_args_defaults_keep_place_errors_off():
    args = parse_args([])
    assert args.place_error_rate == 0.0
    assert args.place_error_range == [0.03, 0.06]


def test_parse_args_rejects_a_bad_place_error_range():
    with pytest.raises(SystemExit):
        parse_args(["--level", "L2", "--place-error-rate", "0.3", "--place-error-range", "0.03", "0.2"])


def test_episode_limit_grows_only_with_place_errors():
    assert episode_limit(None, place_error=False) == cfg.MAX_EPISODE_STEPS
    assert episode_limit(None, place_error=True) == cfg.MAX_EPISODE_STEPS + CORRECTION_BUDGET
    assert episode_limit("goal_switch", True) == cfg.MAX_EPISODE_STEPS_GOAL_SWITCH + CORRECTION_BUDGET


def _record(success, offset=None, corrected=False, steps=0, frac=1.0):
    return {"is_success": success, "place_offset": offset, "corrected": corrected,
            "correction_steps": steps, "label_valid_frac": frac}


def test_summarize_place_errors_reports_the_groups_apart():
    records = [_record(True), _record(True), _record(True),
               _record(True, [0.04, 0.0], True, 10, 0.9),
               _record(False, [0.05, 0.0], True, 20, 0.9),
               _record(False, [0.03, 0.0], False, 0, 0.95)]

    stats = summarize_place_errors(records)

    assert stats["place_error_fraction"] == 0.5
    assert stats["success_rate_clean"] == 1.0
    assert stats["success_rate_place_error"] == pytest.approx(1 / 3)
    assert stats["correction_reached_rate"] == pytest.approx(2 / 3)
    assert stats["correction_steps_mean"] == 15.0


def test_summarize_place_errors_without_errors_gives_none_not_nan():
    stats = summarize_place_errors([_record(True), _record(False)])

    assert stats["place_error_fraction"] == 0.0
    assert stats["success_rate_place_error"] is None
    assert stats["correction_reached_rate"] is None
    assert stats["correction_steps_mean"] is None
