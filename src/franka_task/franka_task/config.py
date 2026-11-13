import numpy as np

# Pose
Q_READY = np.array([0.0, -np.pi/4, 0.0, -3*np.pi/4, 0.0, np.pi/2, np.pi/4])

# Scene
CUBE_POS_DEFAULT = np.array([0.5, 0.0, 0.425])
GOAL_LEFT = np.array([0.0, 0.525, 0.425])
GOAL_RIGHT = np.array([0.0, -0.525, 0.425])
WORKSPACE_BOX = np.array([[-0.15, -0.6, 0.42], [0.70, 0.6, 0.65]])
CLIP_MARGIN = 0.05          # [Z] set to 0.05 rad. It prevents joints from reaching its limit. Joint2 after reaching its limit blocks itself and reset() doesn't work.
                            # joint2 driven exactly onto its limit locks in DART and ignores commands; mechanism unexplained
GOAL_TABLE_BOUND = 0.125    # [W] half of goal table's side
TRANSPORT_CLEARANCE = 0.08  # [P] waypoint above the goal for transport_waypoint; cube bottom 8 cm over the table edge

# Reset
TOL = 0.05
RESET_DT = 1.5             # [W] return to Q_READY is a movement through full space not a step of P
N_SETTLE = 60
N_CUBE_SETTLE = 15

# Action
ACTION_SCALE = 0.05
MAX_JOINT_VEL = 1.0        # [Z] rad/s - this value gives overshoot at level of 0.005 rad. It prevents reaching joint's limit

# Grasp
LIFT_MARGIN_ENTER = 0.02
LIFT_MARGIN_EXIT = 0.01
GRASP_OPENING_MAX = 0.064  # [Z] cube side 0.05 +28%; measured grasp gives 0.040+0.010=0.050
GRASP_OPENING_MIN = 0.036  # [Z] excludes both fully open (0.08) and closed on air (0.0)
GRASP_DIST_THRESH = 0.05
N_GRASP_CONFIRM = 2

# Potential stages
R_XY = GRASP_DIST_THRESH
R_Z = 0.05

# Success / termination
CUBE_DROP_Z = 0.35        # [W] it means cube has fallen below table level
SUCCESS_XY_TOL = 0.05     # [W] table at 0.25, cube 0.05 
SUCCESS_Z_TOL = 0.01      # [W] cube laying on the table has center (Z) in 0.425; tolerated [0.415, 0.435].
SUCCESS_VEL_EPS = 0.01    # [Z]/[P] DART posts exactly 0.0 (2500 samples)

# Observation
OBS_DIM = 3 + 6 + 1 + 3 + 3 + 1  # EE_pos + ori6D + gripper + ee_to_cube + cube_to_goal + is_grasped
GRIPPER_RANGE = (0.0, 0.08)      # [W] total aperture: both fingers, each 0.0-0.04
REL_SCALE = np.array([0.8, 0.8, 0.25])

# Joints
ARM_JOINTS = [f"fr3_joint{i}" for i in range (1, 8)]
GRIPPER_JOINTS = ["fr3_finger_joint1", "fr3_finger_joint2"]

# Reward Weights
W_REACH = 1.0       # [P] 
W_TRANSPORT = 1.0   # [P] 
W_ENERGY = 0.01     # [P] 
W_G = 0.5
W_RELEASE = 0.05    # [P] W_RELEASE / (1-GAMMA) must be significantly below R_SUCCESS

# Rewards
R_GRASP = 1.0       # [P] Once False->True
R_SUCCESS = 20.0    # [P] dominates every other term; under PBRS the shaping sum is bounded by |Phi|
R_DROP = -2.0       # [P] must outweigh the shaping paid out by ending early (|Phi(s0)| /approx 0.93 on L1)

# Training
GAMMA = 0.99

# Curriculum
CURRICULUM_RATE = 0.5
CURRICULUM_HEIGHT = (0.05, 0.2)
CURRICULUM_XY_JITTER = 0.075

# Level 3
PERTURBATIONS = ("displace", "goal_switch")
PERTURB_RNG_STREAM = 1
PLACE_ERROR_RNG_STREAM = 2   
CUBE_START_XY_JITTER = (0.05, 0.15)
CUBE_START_JITTER_TRIGGER = (0.08, 0.12)
CUBE_START_XY_BOX = np.array([[0.25, -0.25], [0.60, 0.25]])  # [Z] IK from Q_READY converges on a 5 cm grid at z=0.425 and HOVER_Z=0.55; x=0.65 fails at hover for |y|>0.15
CUBE_START_EE_CLEARANCE = 0.07                               # [W] open finger 0.04 from EE axis + cube half-side 0.025 + 0.005 margin: no overlap with the fingers in XY
CUBE_START_MAX_TRIES = 1000                                  # [Z] worst-case acceptance 4.6%
GOAL_SWITCH_XY_DIST = 0.45           # [W] start-to-goal XY is 0.515-0.94 m (L2 spawn corners), never crossed at reset; on the direct path still above the main table
MAX_EPISODE_STEPS = 200
MAX_EPISODE_STEPS_GOAL_SWITCH = 300  # [P] expert measured max 171 / p90 162 (40 demos); margin for policies slower than the expert
