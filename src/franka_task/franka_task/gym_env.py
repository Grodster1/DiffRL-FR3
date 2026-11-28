import gymnasium as gym
import numpy as np
import tempfile
import xacro
import rclpy
import franka_task.inverse_kinematics as ik
import franka_task.observations as obs
import franka_task.config as cfg
from franka_task.urdf_utils import strip_finger_mimic
from franka_task.kinematics import FrankaKinematics
from franka_task.perturbations import sample_displaced_cube
from franka_task.ros_bridge import SimInterface

def level_tag(level, perturbation):
    """ Level label for run names: 'L3_displace', or the bare level below L3. """
    return f"{level}_{perturbation}" if perturbation else level


class FrankaPickPlaceEnv(gym.Env):
    
    def __init__(self, dt = 0.05, max_episode_steps = None, level = 'L1', perturbation = None, curriculum_rate = 0.0,
                 transport_waypoint = False):
        self._check_perturbation(level, perturbation)
        xacro_file = "/ws/src/franka_sim/urdf/fr3_gazebo.urdf.xacro"
        urdf_str = strip_finger_mimic(xacro.process_file(xacro_file).toxml())
        with tempfile.NamedTemporaryFile(mode='w', suffix='.urdf', delete=False) as f:
            f.write(urdf_str)
            urdf_path = f.name
        
        self.dt = dt
        self.max_episode_steps = (self._default_max_episode_steps(perturbation)
                                  if max_episode_steps is None else max_episode_steps)
        self.level = level
        self._grasped = False
        self._grasped_streak = 0
        self._just_grasped = False
        self._ever_grasped = False
        self._success = False
        self._dropped = False
        self._curriculum_start = False
        self._perturbation = perturbation
        self._perturb_rng = None
        self._perturbed = False
        self._perturb_step = None
        self._perturb_armed = False
        self._curriculum_rate = float(curriculum_rate)
        self._transport_waypoint = bool(transport_waypoint)
        self._min_ee_to_cube = np.inf
        self._min_cube_to_goal = np.inf
        self._drop_xy = np.full(2, np.nan)
        self._step_count = 0
        self._ik_failures = 0
        self._reset_control_period_stats()

        self.kin = FrankaKinematics(urdf_path)
        self._owns_rclpy = not rclpy.ok()
        
        if self._owns_rclpy:
            rclpy.init()
        self.sim_interface = SimInterface()
        self.sim_interface.wait_for_controllers()
        self.observation_space = gym.spaces.Box(-1.0, 1.0, (cfg.OBS_DIM,), dtype=np.float32)
        self.action_space = gym.spaces.Box(-1.0, 1.0, (4,), dtype=np.float32) # [dx, dy, dz, g]
        _, self.R_frozen = self.kin.fk(cfg.Q_READY)
    
    @staticmethod
    def _check_perturbation(level, perturbation):
        """ L3 = L2 + exactly one perturbation type; L1/L2 never perturb. """
        if level != "L3":
            if perturbation is not None:
                raise ValueError(f"Perturbation '{perturbation}' is available only for L3, got level {level}")
            return

        if perturbation not in cfg.PERTURBATIONS:
            raise ValueError(f"L3 needs a perturbation from {cfg.PERTURBATIONS}, got {perturbation!r}")

    @staticmethod
    def _default_max_episode_steps(perturbation):
        """ Only goal_switch gets a longer horizon """
        return cfg.MAX_EPISODE_STEPS_GOAL_SWITCH if perturbation == "goal_switch" else cfg.MAX_EPISODE_STEPS

    @property
    def obs_dict(self):
        return self._last_obs_dict

    @property
    def joint_velocities(self):
        """ Arm joint velocities [rad/s] from the last state read - used by motion metrics. """
        return np.array(self._last_state["dq_arm"], dtype=float)

    def _solve_ik_path(self, p_to, q_init, step = cfg.ACTION_SCALE):
        """ Chains ACTION_SCALE-sized IK solves. A single jump of 0.6 m calls the
            dq_max guard in solve_ik, which exists for per-step use. """
        q = np.asarray(q_init, dtype=float).copy()
        p_from, _ = self.kin.fk(q)
        n = max(1, int(np.ceil(np.linalg.norm(p_to - p_from) / step)))

        for i in range(1, n + 1):
            q, out = ik.solve_ik(self.kin, q, p_from + (p_to - p_from) * (i / n), self.R_frozen)
            if not out["success"]:
                return q, out

        return q, out
    
    def _go_to(self, q_target, opening, label):
        """ Commands a pose, settles, raises loudly if joints don't arrive."""
        self.sim_interface.publish_gripper_command(opening, cfg.RESET_DT)
        self.sim_interface.publish_arm_command(q_target, cfg.RESET_DT)
        
        for _ in range(cfg.N_SETTLE):
            self.sim_interface.reserve_t(self.dt)
            state = self.sim_interface.wait_for_state()
            if np.linalg.norm(state["q_arm"] - q_target) < cfg.TOL:
                return state
        
        err = state["q_arm"] - q_target
        stuck = [f"{cfg.ARM_JOINTS[j]}={state['q_arm'][j]:.3f}" for j in np.flatnonzero(np.abs(err)>cfg.TOL / np.sqrt(err.size))]
        raise RuntimeError(f"Joints: {stuck} didn't reach {label}. Distance: {err}")
    
    def _sample_release_pose(self):
        """ EE pose above the goal: goal_pos + [jitter_x, jitter_y, h]. """
        jitter = self.np_random.uniform(-cfg.CURRICULUM_XY_JITTER, cfg.CURRICULUM_XY_JITTER, size = 2)
        h = self.np_random.uniform(*cfg.CURRICULUM_HEIGHT)
        p_ee = self.goal_pos + np.concatenate([jitter, [h]])
        return ik.clip_to_workspace(p_ee, cfg.WORKSPACE_BOX)
    
    def _start_holding_cube(self):
        p_ee = self._sample_release_pose()
        q_place, out = self._solve_ik_path(p_ee, cfg.Q_READY)
        if not out["success"]:
            return False
        try:
            self._go_to(q_place, cfg.GRASP_OPENING_MAX, "curriculum place pose")
        except RuntimeError:
            return False
        
        for _ in range(cfg.N_CUBE_SETTLE):
            self.sim_interface.reserve_t(self.dt)
        
        state = self.sim_interface.wait_for_state()    
        p_achieved, _ = self.kin.fk(state["q_arm"])
        self.sim_interface.set_cube_pose(p_achieved)
        
        self.sim_interface.publish_gripper_command(cfg.GRIPPER_RANGE[0], self.dt)
        for _ in range(cfg.N_CUBE_SETTLE):
            self.sim_interface.reserve_t(self.dt)
            
        self._ever_grasped = True
        
        for _ in range(cfg.N_GRASP_CONFIRM + 1):
            self.sim_interface.reserve_t(self.dt)
            self._get_obs()

        if not self._grasped:
            self._ever_grasped = False
            self._grasped_streak = 0
        return self._grasped
        
    def _maybe_perturb(self):
        """ L3: at most one perturbation per episode, triggered by the scene state, not by
            step number - methods move at different speeds."""
        if self._perturbation is None or self._perturbed:
            return
        if self._perturbation == "displace":
            self._maybe_displace()
        else:
            self._maybe_switch_goal()

    def _maybe_switch_goal(self):
        """ 'goal_switch': once the held cube is GOAL_SWITCH_XY_DIST from its goal, the goal
            moves to the other side table. """
        grasped = self._last_obs_dict["is_grasped"]
        d = np.linalg.norm(self._last_obs_dict["cube_to_goal"][:2])
        if grasped and d > cfg.GOAL_SWITCH_XY_DIST:
            self._perturb_armed = True
        if not (self._perturb_armed and grasped and d <= cfg.GOAL_SWITCH_XY_DIST):
            return

        self.goal_pos = (cfg.GOAL_RIGHT if self.goal_pos[1] > 0 else cfg.GOAL_LEFT).copy()
        self._min_cube_to_goal = np.inf     # the episode minimum refers to the final goal only
        self._perturbed = True
        self._perturb_step = self._step_count

    def _maybe_displace(self):
        """ 'displace': when the EE closes in on a cube it does not hold, teleports the
            cube 5-15 cm away. """
        if self._last_obs_dict["is_grasped"]:
            return

        d = np.linalg.norm(self._last_obs_dict["ee_to_cube"])

        if d > cfg.CUBE_START_JITTER_TRIGGER[1]:
            self._perturb_armed = True
        if not self._perturb_armed or not cfg.CUBE_START_JITTER_TRIGGER[0] <= d <= cfg.CUBE_START_JITTER_TRIGGER[1]:
            return

        ee_pos = self._last_obs_dict["ee_pos"]
        cube_pos = ee_pos + self._last_obs_dict["ee_to_cube"]
        new_pos = sample_displaced_cube(self._perturb_rng, cube_pos, ee_pos,
                                        cfg.CUBE_START_XY_BOX, cfg.CUBE_START_XY_JITTER,
                                        cfg.CUBE_START_EE_CLEARANCE, cfg.CUBE_START_MAX_TRIES)
        self.sim_interface.set_cube_pose(new_pos)
        self._perturbed = True
        self._perturb_step = self._step_count

    def _sample_cube_pos(self):
        """ Samples cube's starting position - used for L2. """
        x = self.np_random.uniform(0.4, 0.6)
        y = self.np_random.uniform(-0.2, 0.2)
        z = 0.425
        return np.array([x,y,z])
    
    def _transport_distance(self, is_in_goal_bounds_xy):
        """ Remaining transport distance. Straight line to the goal by default.
            With `transport_waypoint' the path goes through a point TRANSPORT_CLEARANCE above the goal """
        cube_to_goal = self._last_obs_dict["cube_to_goal"]
        if not self._transport_waypoint or is_in_goal_bounds_xy:
            return np.linalg.norm(cube_to_goal)

        cube_to_waypoint = cube_to_goal + np.array([0.0, 0.0, cfg.TRANSPORT_CLEARANCE])
        return np.linalg.norm(cube_to_waypoint) + cfg.TRANSPORT_CLEARANCE

    def _state_cost(self):
        """Computes State Cost instead of Potential-Based Shaping Reward """
        d_reach = np.linalg.norm(self._last_obs_dict["ee_to_cube"])
        d_xy = np.linalg.norm(self._last_obs_dict["ee_to_cube"][:2])
        d_z = np.abs(self._last_obs_dict["ee_to_cube"][2])
        cube_z = self._last_obs_dict["ee_to_cube"][2] + self._last_obs_dict["ee_pos"][2]
        on_goal = (np.linalg.norm(self._last_obs_dict["cube_to_goal"][:2]) < cfg.SUCCESS_XY_TOL) and abs(self._last_obs_dict["cube_to_goal"][2]) < cfg.SUCCESS_Z_TOL
        bounds_xy = np.abs(self._last_obs_dict["cube_to_goal"][:2])
        is_in_goal_bounds_xy = np.all(bounds_xy < cfg.GOAL_TABLE_BOUND)
        d_transport = self._transport_distance(is_in_goal_bounds_xy)
        
        s1 = 1 - np.clip(d_xy / cfg.R_XY, 0, 1)                                                     # align in XY
        s2 = s1 * (1 - np.clip(d_z / cfg.R_Z, 0, 1))                                                # align in Z
        s3 = s2 * (cfg.GRASP_OPENING_MIN < self._last_obs_dict["gripper"] < cfg.GRASP_OPENING_MAX)  # gripped on cube
        s4 = s3 * np.clip((cube_z - cfg.CUBE_POS_DEFAULT[2]) / cfg.LIFT_MARGIN_ENTER, 0, 1)         # lifted
        
        progress = (s1 + s2 + s3 + s4) / 4
        
        phi = -cfg.W_TRANSPORT * d_transport
        
        if not (self._last_obs_dict["is_grasped"] or is_in_goal_bounds_xy):
            phi -= cfg.W_REACH * d_reach + cfg.W_G*(1-progress)
        
        if on_goal and not self._last_obs_dict["is_grasped"] and self._last_obs_dict["gripper"] > cfg.GRASP_OPENING_MAX:
            phi += cfg.W_RELEASE
        
        return phi
    
    def _sample_goal_cube_pos(self):
        """ L1: static target (left table). L2/L3: random left or right. """
        if self.level == "L1":
            return cfg.GOAL_LEFT.copy()
        return (cfg.GOAL_LEFT if self.np_random.random() < 0.5 else cfg.GOAL_RIGHT).copy()

    def _get_obs(self):
        """ Returns normalized observation dictionary and saves last state. """
        self._last_state = self.sim_interface.wait_for_state()
        state = self._last_state
        self._last_obs_dict = obs.build_obs_dict(
            state["q_arm"], 
            state["gripper_opening"], 
            state["cube_pos"], 
            self.goal_pos, 
            self.kin
        )
        self._last_obs_dict["is_grasped"] = self._update_grasped(
            self._last_obs_dict["ee_to_cube"],
            state["cube_pos"],
            state["gripper_opening"]
        )
        self._min_ee_to_cube = min(
            self._min_ee_to_cube,
            float(np.linalg.norm(self._last_obs_dict["ee_to_cube"]))
        )
        
        self._min_cube_to_goal = min(
            self._min_cube_to_goal,
            float(np.linalg.norm(self._last_obs_dict["cube_to_goal"]))
        )
        return obs.normalize(self._last_obs_dict)

    def _reset_control_period_stats(self):
        self._t_last_cmd = None
        self._sim_dt_sum = 0.0
        self._sim_dt_max = 0.0
        self._sim_dt_n = 0

    def _record_control_period(self, t_cmd):
        """ Measures the real control period: sim time between two consecutive
            command publications. """

        if self._t_last_cmd is not None:
            sim_dt = t_cmd - self._t_last_cmd
            self._sim_dt_sum += sim_dt
            self._sim_dt_max = max(self._sim_dt_max, sim_dt)
            self._sim_dt_n += 1

        self._t_last_cmd = t_cmd

    @property
    def sim_dt_mean(self):
        """ Mean control period so far this episode; `dt` when nothing overruns. """
        return self._sim_dt_sum / self._sim_dt_n if self._sim_dt_n else self.dt
    
    def _get_info(self):
        """ Per-step info. The episode-level flags ("is_success", "is_grasped",
            "min_ee_to_cube") summarize the whole episode."""
        return {
            "cube_to_goal": self._last_obs_dict["cube_to_goal"],
            "ik_failures": self._ik_failures,
            "is_success": self._success,
            "is_grasped": self._ever_grasped,
            "dropped": self._dropped,
            "min_ee_to_cube": self._min_ee_to_cube,
            "sim_dt_mean": self.sim_dt_mean,
            "sim_dt_max": self._sim_dt_max,
            "min_cube_to_goal": self._min_cube_to_goal,
            "drop_x": float(self._drop_xy[0]),
            "drop_y": float(self._drop_xy[1]),
            "curriculum_start": self._curriculum_start,
            "goal_side": "left" if self.goal_pos[1] > 0 else "right",
            "perturbed": self._perturbed,
            "perturb_step": self._perturb_step
        }
    
    def _compute_reward(self, action, just_grasped, success):
        """ Computes reward additively. It computes dense reward based on state cost"""

        reward = self._state_cost()

        if just_grasped:
            reward += cfg.R_GRASP

        if success:
            reward += cfg.R_SUCCESS

        reward -= cfg.W_ENERGY * np.sum(action**2)

        return reward
    
    def _standard_start(self):
        self._go_to(cfg.Q_READY, cfg.GRIPPER_RANGE[1], "Q_READY")
        if self.level == "L1":
            cube_pos = cfg.CUBE_POS_DEFAULT.copy()
        else:
            cube_pos = self._sample_cube_pos()

        self.goal_pos = self._sample_goal_cube_pos()        
        self.sim_interface.set_cube_pose(cube_pos)
        
        for _ in range(cfg.N_CUBE_SETTLE):
            self.sim_interface.reserve_t(self.dt)
    
    def _update_grasped(self, ee_to_cube, cube_pos, gripper_opening):
        """ Checks whether cube is being held using _grasped_streak tracking
            We need streak to be over N_GRASP_CONFIRM."""
        
        self._just_grasped = False

        holding = (cfg.GRASP_OPENING_MIN < gripper_opening < cfg.GRASP_OPENING_MAX and np.linalg.norm(ee_to_cube) < cfg.GRASP_DIST_THRESH)
        if self._grasped:
            if not holding or cube_pos[2] < cfg.CUBE_POS_DEFAULT[2] + cfg.LIFT_MARGIN_EXIT:
                self._grasped = False
                self._grasped_streak = 0
        else:
            if holding and cube_pos[2] > cfg.CUBE_POS_DEFAULT[2] + cfg.LIFT_MARGIN_ENTER:
                self._grasped_streak += 1
            else:
                self._grasped_streak = 0
            if self._grasped_streak >= cfg.N_GRASP_CONFIRM:
                self._grasped = True
                self._just_grasped = not self._ever_grasped
                self._ever_grasped = True

        return self._grasped
        
    def _is_success(self, cube_pos, cube_vel, grasped):
        """ Checks if cube is final goal position within tolerance """
        
        on_target_xy = np.linalg.norm(cube_pos[:2] - self.goal_pos[:2]) < cfg.SUCCESS_XY_TOL
        on_table = abs(cube_pos[2] - self.goal_pos[2]) < cfg.SUCCESS_Z_TOL
        at_rest = np.linalg.norm(cube_vel) < cfg.SUCCESS_VEL_EPS
        
        return bool(on_target_xy and on_table and at_rest and not grasped)
    
    def reset(self, seed=None, options=None):
        """ Sequence: move away arm -> spawn cube """
        
        super().reset(seed=seed)
        if seed is not None:
            self._perturb_rng = np.random.default_rng([seed, cfg.PERTURB_RNG_STREAM])
        elif self._perturb_rng is None:
            self._perturb_rng = np.random.default_rng()
        self._perturbed = False
        self._perturb_step = None
        self._perturb_armed = False
        self._step_count = 0
        self._ik_failures = 0
        self._grasped_streak = 0
        self._grasped = False
        self._just_grasped = False
        self._ever_grasped = False
        self._success = False
        self._dropped = False
        self._reset_control_period_stats()
         
        self._standard_start()
        self._curriculum_start = False
        if self.np_random.random() < self._curriculum_rate:
            self._curriculum_start = self._start_holding_cube()
            if not self._curriculum_start:
                self._standard_start()
                
        self._min_ee_to_cube = np.inf
        self._min_cube_to_goal = np.inf
        self._drop_xy = np.full(2, np.nan)
            
        observation = self._get_obs()
        info = self._get_info()
            
        return observation, info
    
    def step(self, action):
        action = np.asarray(action, dtype=float)
        state = self.sim_interface.wait_for_state()
        q_current = state["q_arm"]
        
        p_ee_current, _ = self.kin.fk(q_current)
        delta = action[:3] * cfg.ACTION_SCALE
        p_des = p_ee_current + delta
        p_des= ik.clip_to_workspace(p_des, cfg.WORKSPACE_BOX)
        
        q_target, ik_output = ik.solve_ik(self.kin, q_current, p_des, self.R_frozen)
        
        if not ik_output["success"]:
            q_target = q_current
            
        q_target = ik.limit_joint_step(q_current, q_target, cfg.MAX_JOINT_VEL * self.dt)
        
        opening = cfg.GRIPPER_RANGE[1] if action[3] > 0 else cfg.GRIPPER_RANGE[0]

        self._record_control_period(self.sim_interface.sim_time())
        self.sim_interface.publish_arm_command(q_target, self.dt)
        self.sim_interface.publish_gripper_command(opening, self.dt)
        self._maybe_perturb()
        self.sim_interface.reserve_t(self.dt)
        
        observation = self._get_obs()
        state = self._last_state

        grasped = self._last_obs_dict["is_grasped"]
        success = self._is_success(state["cube_pos"], state["cube_vel"], grasped)
        dropped = bool(state["cube_pos"][2] < cfg.CUBE_DROP_Z)
        
        if dropped and not self._dropped:
            self._drop_xy = state["cube_pos"][:2].copy()

        self._success = success
        self._dropped = dropped
        
        self._step_count += 1
        terminated = success
        truncated = bool(self._step_count >= self.max_episode_steps)
        
        reward = self._compute_reward(action, self._just_grasped, success)

        if not ik_output["success"]:
            self._ik_failures += 1

        info = self._get_info()
        

        return observation, reward, terminated, truncated, info

    def close(self):
        """ Cleans up ROS node. Gymnasium calls close() from __del__,
            and SB3 at the end of the training phase. `rclpy.shutdown()` 
            only if we performed init(). """
        
        if getattr(self, "sim_interface", None) is not None:
            self.sim_interface.destroy_node()
            self.sim_interface = None

        if getattr(self, "_owns_rclpy", False) and rclpy.ok():
            rclpy.shutdown()
            self._owns_rclpy = False
        
        
        
        
        
        
        
        
        
        
