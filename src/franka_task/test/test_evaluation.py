import numpy as np
import pytest

from franka_task.evaluation import motion_metrics, run_episode, summarize, wilson_interval


def test_wilson_interval_stays_inside_unit_range_at_the_edges():
    low, high = wilson_interval(0, 50)
    assert low == 0.0 and 0.0 < high < 0.1

    low, high = wilson_interval(50, 50)
    assert 0.9 < low < 1.0 and high == 1.0


def test_wilson_interval_contains_the_point_estimate():
    low, high = wilson_interval(9, 50)
    assert low < 9 / 50 < high


class FakeEnv:
    """ Holds the cube for the first two steps, then lets go; ends after `n` steps. """

    def __init__(self, n=4):
        self.n = n
        self.t = 0

    @property
    def obs_dict(self):
        # EE moves 1 cm along x per step
        return {"is_grasped": self.t < 2, "ee_pos": np.array([0.01 * self.t, 0.0, 0.5])}

    @property
    def joint_velocities(self):
        return np.full(7, 0.1)

    def _info(self):
        return {"is_success": False, "is_grasped": True, "dropped": False,
                "curriculum_start": False, "min_ee_to_cube": 0.01,
                "min_cube_to_goal": 0.07, "cube_to_goal": np.array([0.06, 0.0, 0.0]),
                "ik_failures": 0, "goal_side": "left", "perturbed": False, "perturb_step": None,
                "sim_dt_mean": 0.05}

    def reset(self):
        self.t = 0
        return np.zeros(17), self._info()

    def step(self, action):
        self.t += 1
        return np.zeros(17), -1.0, False, self.t >= self.n, self._info()


def test_release_attempts_count_only_open_commands_while_holding():
    # open on every step: 2 steps holding, 2 steps after the grasp is gone
    record = run_episode(FakeEnv(n=4), lambda obs: np.array([0.0, 0.0, 0.0, 1.0]))
    assert record["release_attempts"] == 2
    assert record["length"] == 4
    assert record["return"] == -4.0
    assert record["final_cube_to_goal_xy"] == pytest.approx(0.06)


def test_closed_gripper_never_counts_as_a_release_attempt():
    record = run_episode(FakeEnv(n=4), lambda obs: np.array([0.0, 0.0, 0.0, -1.0]))
    assert record["release_attempts"] == 0


def test_stateful_policy_is_reset_before_every_episode():
    class Stateful:
        def __init__(self):
            self.resets, self.calls_since_reset = 0, []

        def reset(self):
            self.resets += 1
            self.calls_since_reset.append(0)

        def __call__(self, obs):
            self.calls_since_reset[-1] += 1
            return np.array([0.0, 0.0, 0.0, -1.0])

    act, env = Stateful(), FakeEnv(n=3)
    run_episode(env, act)
    run_episode(env, act)
    assert act.resets == 2
    assert act.calls_since_reset == [3, 3]


def _record(success=False, dropped=False, xy=0.06, release_attempts=0):
    return {"return": -10.0, "length": 200, "is_success": success, "is_grasped": True,
            "dropped": dropped, "release_attempts": release_attempts,
            "final_cube_to_goal_xy": xy, "ik_failures": 0}


def test_summarize_takes_the_missed_median_only_from_undropped_failures():
    records = [_record(success=True, xy=0.01), _record(dropped=True, xy=0.5),
               _record(xy=0.06), _record(xy=0.08, release_attempts=3)]
    stats = summarize(records)

    assert stats["success_rate"] == 0.25
    assert stats["drop_rate"] == 0.25
    assert stats["release_attempt_rate"] == 0.25
    assert stats["missed_final_xy_median"] == pytest.approx(0.07)


def test_run_episode_records_motion_of_the_episode():
    record = run_episode(FakeEnv(n=4), lambda obs: np.array([0.2, 0.0, 0.0, -1.0]))
    assert record["ee_path_length"] == pytest.approx(0.04)
    assert record["duration_s"] == pytest.approx(0.2)
    assert record["joint_jerk_rms"] == 0.0          # constant joint velocity
    assert record["action_delta_mean"] == 0.0
    assert record["gripper_switches"] == 0
    assert record["recovery_steps"] is None         # not perturbed


def test_uniform_motion_has_no_acceleration_or_jerk():
    t = np.arange(6)
    m = motion_metrics(ee_path=np.stack([0.03 * t, 0 * t, 0 * t], axis=1),
                       dq_path=np.full((6, 7), 0.5), actions=np.tile([0.6, 0, 0, 1.0], (5, 1)), dt=0.05)
    assert m["ee_path_length"] == pytest.approx(0.15)
    assert m["joint_acc_sq_mean"] == 0.0
    assert m["joint_jerk_rms"] == 0.0


def test_velocity_step_shows_up_as_acceleration_and_jerk():
    dq = np.zeros((5, 7))
    dq[3:, 0] = 0.1                                 # one joint jumps by 0.1 rad/s between samples
    m = motion_metrics(np.zeros((5, 3)), dq, np.zeros((4, 4)), dt=0.05)
    # one non-zero acceleration (2 rad/s^2) out of 4 differences
    assert m["joint_acc_sq_mean"] == pytest.approx(4.0 / 4)
    assert m["joint_jerk_rms"] > 0.0


def test_gripper_switches_count_sign_changes_of_the_command():
    actions = np.zeros((6, 4))
    actions[:, 3] = [1, 1, -1, -1, 1, -1]           # open, close (grasp), open (release), close
    assert motion_metrics(np.zeros((7, 3)), np.zeros((7, 7)), actions, 0.05)["gripper_switches"] == 3


def test_recovery_steps_count_from_the_perturbation_to_success():
    class Perturbed(FakeEnv):
        def _info(self):
            info = super()._info()
            info.update(is_success=self.t >= self.n, perturbed=self.t >= 1,
                        perturb_step=1 if self.t >= 1 else None)
            return info

    record = run_episode(Perturbed(n=4), lambda obs: np.array([0.0, 0.0, 0.0, -1.0]))
    assert record["recovery_steps"] == 3


def test_precision_and_motion_come_only_from_successes():
    ok = dict(_record(success=True, xy=0.01), length=80, duration_s=4.0, ee_path_length=1.0)
    ok2 = dict(_record(success=True, xy=0.03), length=100, duration_s=5.0, ee_path_length=1.2)
    fail = dict(_record(xy=0.06), duration_s=10.0, ee_path_length=3.0)
    stats = summarize([ok, ok2, fail])

    assert stats["place_xy_mean"] == pytest.approx(0.02)
    assert stats["duration_s_median"] == pytest.approx(4.5)
    assert stats["ee_path_length_median"] == pytest.approx(1.1)
    assert stats["success_length_median"] == pytest.approx(90)


def test_records_from_before_the_motion_metrics_still_summarize():
    stats = summarize([_record(success=True, xy=0.02), _record()])
    assert stats["place_xy_median"] == pytest.approx(0.02)
    assert np.isnan(stats["joint_jerk_rms_median"])
    assert np.isnan(stats["recovery_steps_median"])


def test_no_successes_gives_nan_instead_of_crashing():
    stats = summarize([_record(), _record(dropped=True)])
    assert np.isnan(stats["place_xy_mean"]) and np.isnan(stats["duration_s_median"])
