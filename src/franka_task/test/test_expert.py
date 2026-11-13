"""Tests for `expert.py`- no Gazebo. Observations are built by hand."""

import numpy as np

import franka_task.config as cfg
from franka_task.expert import (HOVER_Z, PHASE_BUDGET, PLACE, REPLAN_XY_TOL, SWITCH_TRANSPORT_BUDGET,
                              TRANSPORT, ScriptedExpert)

CUBE = cfg.CUBE_POS_DEFAULT
HOVER = np.array([CUBE[0], CUBE[1], HOVER_Z])


def obs(ee, cube, goal=cfg.GOAL_LEFT):
    ee, cube = np.asarray(ee, dtype=float), np.asarray(cube, dtype=float)
    return {"ee_pos": ee, "ee_to_cube": cube - ee, "cube_to_goal": np.asarray(goal) - cube}


def descending_expert():
    """Expert that has just reached the hover point above CUBE."""
    expert = ScriptedExpert()
    expert.act(obs(HOVER, CUBE))
    assert expert.phase == "DESCEND"
    return expert


def test_descend_keeps_going_while_the_cube_stays():
    expert = descending_expert()
    ee = HOVER - np.array([0.0, 0.0, 0.05])
    small_drift = CUBE + np.array([0.5 * REPLAN_XY_TOL, 0.0, 0.0])

    expert.act(obs(ee, small_drift))

    assert expert.phase == "DESCEND"
    assert expert.replans == 0


def test_moved_cube_sends_descend_back_to_approach():
    """Regression (26.10.2026): DESCEND chased a displaced cube diagonally and timed
    out its budget in 23/40 L3 demos."""
    expert = descending_expert()
    ee = HOVER - np.array([0.0, 0.0, 0.03])
    moved = CUBE + np.array([0.10, 0.0, 0.0])

    action = expert.act(obs(ee, moved))

    assert expert.phase == "APPROACH"
    assert expert.replans == 1
    assert not expert.failed
    assert action[2] > 0          # climbs back towards the hover height
    assert action[0] > 0          # and heads over the new cube position
    assert action[3] > 0          # gripper stays open


def test_replan_restarts_the_approach_budget():
    expert = descending_expert()
    for _ in range(5):
        expert.act(obs(HOVER - np.array([0.0, 0.0, 0.03]), CUBE))   # spends DESCEND steps

    expert.act(obs(HOVER - np.array([0.0, 0.0, 0.03]), CUBE + np.array([0.10, 0.0, 0.0])))

    assert expert.phase == "APPROACH"
    assert expert._phase_steps == 1


def test_reset_clears_replans():
    expert = descending_expert()
    expert.act(obs(HOVER, CUBE + np.array([0.10, 0.0, 0.0])))

    expert.reset()

    assert expert.replans == 0


CARRIED = np.array([0.30, 0.20, cfg.CUBE_POS_DEFAULT[2] + 0.12])   # held cube on the way to the left goal


def carried_obs(goal, cube=CARRIED):
    return obs(cube, cube, goal)     # held: TCP sits at the cube centre


def expert_in(phase, steps=5, goal=cfg.GOAL_LEFT):
    expert = ScriptedExpert()
    expert._phase = phase
    for _ in range(steps):
        expert.act(carried_obs(goal))
    expert._phase = phase          # stay in the phase even if a step happened to reach it
    return expert


def test_goal_switch_restarts_the_transport_budget():
    expert = expert_in(TRANSPORT)

    action = expert.act(carried_obs(cfg.GOAL_RIGHT))

    assert expert.phase == "TRANSPORT"
    assert expert._phase_steps == 1
    assert expert.replans == 1
    assert action[1] < 0           # heads to the right table
    assert action[3] < 0           # keeps the gripper shut


def test_goal_switch_during_place_returns_to_transport():
    """PLACE lowers the cube onto the goal; after a switch it must be carried at hover height."""
    expert = expert_in(PLACE)

    expert.act(carried_obs(cfg.GOAL_RIGHT))

    assert expert.phase == "TRANSPORT"
    assert expert.replans == 1


def test_a_steady_goal_is_not_a_switch():
    expert = expert_in(TRANSPORT, steps=10)

    assert expert.replans == 0


def test_transport_after_a_switch_gets_the_longer_budget():
    """Regression (26.10.2026): 3/40 goal_switch demos timed out TRANSPORT exactly
    76 steps after the switch."""
    expert = expert_in(TRANSPORT)
    expert.act(carried_obs(cfg.GOAL_RIGHT))
    far = CARRIED + np.array([0.0, 0.3, 0.0])     # never reaches the goal

    for _ in range(PHASE_BUDGET[TRANSPORT] + 5):
        expert.act(carried_obs(cfg.GOAL_RIGHT, cube=far))
    assert not expert.failed

    for _ in range(SWITCH_TRANSPORT_BUDGET):
        expert.act(carried_obs(cfg.GOAL_RIGHT, cube=far))
    assert expert.failed and expert.failure_phase == "TRANSPORT"


def test_regular_transport_keeps_its_budget():
    expert = expert_in(TRANSPORT, steps=0)
    far = CARRIED + np.array([0.0, 0.3, 0.0])

    for _ in range(PHASE_BUDGET[TRANSPORT]):
        expert.act(carried_obs(cfg.GOAL_LEFT, cube=far))

    assert expert.failed


def test_reset_restores_the_transport_budget():
    expert = expert_in(TRANSPORT)
    expert.act(carried_obs(cfg.GOAL_RIGHT))

    expert.reset()

    assert expert._budget() == PHASE_BUDGET[expert._phase]


# --- corrective demonstrations (place_offset) ------------------------------------------

from franka_task.expert import (CORRECTION_BUDGET, CORRECTION_LIFT, RELEASE, SETTLE,
                                sample_place_offset, worst_case_steps)

GOAL = cfg.GOAL_LEFT
OFFSET = np.array([0.04, -0.02, 0.0])
ABOVE_GOAL = GOAL + np.array([0.0, 0.0, 0.12])     # end of TRANSPORT: held cube at hover over the goal


def placing_expert(offset=OFFSET):
    expert = ScriptedExpert(place_offset=offset)
    expert._phase = PLACE
    return expert


def held(cube, goal=GOAL):
    return obs(cube, cube, goal)


def run_held_cube(expert, cube, goal=GOAL, max_steps=100):
    """ Ideal tracking: the held cube moves by exactly the commanded delta and cannot
        go below the table. Returns the visited cube positions and the label flags. """
    cube = np.array(cube, dtype=float)
    cubes, labels = [cube.copy()], []
    for _ in range(max_steps):
        if expert._phase >= RELEASE or expert.failed:
            break
        action = expert.act(held(cube, goal))
        labels.append(expert.label_valid)
        cube = cube + action[:3] * cfg.ACTION_SCALE
        cube[2] = max(cube[2], goal[2])
        cubes.append(cube.copy())
    return np.array(cubes), np.array(labels)


def test_sample_place_offset_rate_zero_is_always_clean():
    rng = np.random.default_rng(0)
    assert all(sample_place_offset(rng, 0.0, (0.03, 0.06)) is None for _ in range(100))


def test_sample_place_offset_stays_in_the_radius_range_and_on_the_table_plane():
    rng = np.random.default_rng(0)
    offsets = [sample_place_offset(rng, 1.0, (0.03, 0.06)) for _ in range(500)]
    radii = np.array([np.linalg.norm(o[:2]) for o in offsets])
    assert radii.min() >= 0.03 and radii.max() <= 0.06
    assert all(o[2] == 0.0 for o in offsets)


def test_sample_place_offset_covers_every_direction():
    rng = np.random.default_rng(0)
    offsets = np.array([sample_place_offset(rng, 1.0, (0.03, 0.06)) for _ in range(500)])
    quadrants = {(x > 0, y > 0) for x, y in offsets[:, :2]}
    assert len(quadrants) == 4


def test_sample_place_offset_rate_matches_the_fraction():
    rng = np.random.default_rng(0)
    hits = sum(sample_place_offset(rng, 0.3, (0.03, 0.06)) is not None for _ in range(4000))
    assert abs(hits / 4000 - 0.3) < 0.03


def test_worst_case_steps_adds_the_correction_budget():
    clean = sum(v for k, v in PHASE_BUDGET.items() if k != SETTLE)
    assert worst_case_steps() == clean
    assert worst_case_steps(place_error=True) == clean + CORRECTION_BUDGET


def test_place_with_an_offset_heads_for_the_wrong_spot():
    expert = placing_expert()

    action = expert.act(held(ABOVE_GOAL))

    assert np.sign(action[0]) == np.sign(OFFSET[0])
    assert np.sign(action[1]) == np.sign(OFFSET[1])
    assert action[2] < 0
    assert not expert.label_valid


def test_clean_place_releases_straight_away():
    expert = placing_expert(offset=None)

    cubes, labels = run_held_cube(expert, ABOVE_GOAL)

    assert expert.phase == "RELEASE"
    assert not expert.correcting
    assert labels.all()


def test_reaching_the_wrong_spot_starts_the_correction_instead_of_release():
    expert = placing_expert()
    wrong_spot = GOAL + OFFSET

    expert.act(held(wrong_spot))

    assert expert.phase == "PLACE/LIFT_OFF"
    assert expert.correcting
    assert not expert.label_valid          # the step that put the cube down was the mistake
    expert.act(held(wrong_spot))
    assert expert.label_valid              # every step of the correction is a valid label


def test_lift_off_goes_straight_up():
    expert = placing_expert()
    expert.act(held(GOAL + OFFSET))

    action = expert.act(held(GOAL + OFFSET))

    assert action[0] == 0.0 and action[1] == 0.0
    assert action[2] > 0
    assert action[3] < 0                   # keeps holding the cube


def test_correction_ends_on_the_goal_and_then_releases():
    expert = placing_expert()

    cubes, labels = run_held_cube(expert, ABOVE_GOAL)

    assert not expert.failed
    assert expert.phase == "RELEASE"
    assert np.linalg.norm(cubes[-1] - GOAL) < expert.pos_tol
    # the cube was put down on the wrong spot and lifted from there before moving over the goal
    on_wrong_spot = np.linalg.norm(cubes - (GOAL + OFFSET), axis=1) < expert.pos_tol
    assert on_wrong_spot.any()
    assert cubes[:, 2].max() >= GOAL[2] + CORRECTION_LIFT - expert.pos_tol


def test_label_mask_is_one_invalid_block_followed_by_valid_labels():
    expert = placing_expert()

    _, labels = run_held_cube(expert, ABOVE_GOAL)

    first_valid = int(np.argmax(labels))
    assert first_valid > 0
    assert not labels[:first_valid].any()
    assert labels[first_valid:].all()
    assert expert.correction_steps == len(labels) - first_valid


def test_correction_does_not_drag_the_cube_along_the_table():
    expert = placing_expert()

    cubes, _ = run_held_cube(expert, ABOVE_GOAL)

    start = int(np.argmax(np.linalg.norm(cubes - (GOAL + OFFSET), axis=1) < expert.pos_tol))
    after = cubes[start:]
    on_table = after[:, 2] < GOAL[2] + 1e-6
    xy_from_wrong_spot = np.linalg.norm(after[:, :2] - (GOAL + OFFSET)[:2], axis=1)
    # while the cube touches the table near the wrong spot it does not move sideways
    near = on_table & (xy_from_wrong_spot < 0.02)
    assert np.all(xy_from_wrong_spot[near] < expert.pos_tol)


def test_stuck_correction_fails_after_its_budget():
    expert = placing_expert()
    wrong_spot = GOAL + OFFSET
    expert.act(held(wrong_spot))           # starts the correction

    for _ in range(CORRECTION_BUDGET):
        expert.act(held(wrong_spot))       # the cube never lifts

    assert expert.failed and expert.failure_phase == "PLACE"


def test_correction_budget_replaces_the_place_budget():
    expert = placing_expert()
    wrong_spot = GOAL + OFFSET
    expert.act(held(wrong_spot))

    for _ in range(PHASE_BUDGET[PLACE] + 1):
        expert.act(held(wrong_spot))

    assert not expert.failed


def test_goal_switch_during_correction_comes_back_as_a_clean_place():
    expert = placing_expert()
    expert.act(held(GOAL + OFFSET))
    assert expert.correcting

    expert.act(held(GOAL + OFFSET, goal=cfg.GOAL_RIGHT))

    assert expert.phase == "TRANSPORT"
    assert expert._target_goal(cfg.GOAL_RIGHT) is cfg.GOAL_RIGHT   # no second deliberate mistake


def test_transport_before_place_is_a_valid_label():
    expert = ScriptedExpert(place_offset=OFFSET)
    expert._phase = TRANSPORT

    expert.act(carried_obs(GOAL))

    assert expert.label_valid


def test_reset_clears_the_correction_but_keeps_the_offset():
    expert = placing_expert()
    run_held_cube(expert, ABOVE_GOAL)

    expert.reset()

    assert not expert.correcting
    assert expert.correction_steps == 0
    assert expert.label_valid
    assert expert._budget() == PHASE_BUDGET[expert._phase]
    np.testing.assert_array_equal(expert.place_offset, OFFSET)
