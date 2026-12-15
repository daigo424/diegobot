"""PPO teacher for picking up the block: the pick task without cameras, with rewards and many envs.

The teacher sees the block pose directly; its motions are later replayed with cameras to make VLA training data.
Import only after the simulation app has started (Isaac Lab's train script registers it through
``diegobot_tasks.register``).
"""

import math

import isaaclab.envs.mdp as mdp
import torch
from isaaclab.utils.math import matrix_from_quat
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import RewardTermCfg as RewTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.utils import configclass
from isaaclab_rl.rsl_rl import RslRlMLPModelCfg, RslRlOnPolicyRunnerCfg, RslRlPpoAlgorithmCfg
from pick_block_env import (
    ARM, ARM_JOINTS, BLOCK_SIZE, GRASP_DISTANCE, LIFT_HEIGHT, PickBlockEnvCfg, gripper_angle, place_block, reset_arm)

GRIPPER_OPEN = 0.7
GRIPPER_CLOSE = -0.1745
# Closed across the 3 cm block the jaw stops in this range; below it the fingertips only pinch an edge, above it the
# jaws are open.
HELD_GRIPPER_RANGE = (0.18, 0.5)
# Lowest corner of a lifted block above the floor; a block hanging tilted in the jaws still counts.
LIFTED_CORNER = 0.02
# Wider than the real evaluation positions so the teacher also learns the poses next to the chassis.
POSE_RANGE = {'x': (0.08, 0.22), 'y': (0.0, 0.18), 'yaw': (-math.pi / 2, math.pi / 2)}


def block_yaw(env):
    q = env.scene['block'].data.root_quat_w.torch  # x, y, z, w
    x, y, z, w = q.unbind(1)
    return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y ** 2 + z ** 2))


def block_in_base(env):
    """Block centre in base_footprint and its yaw as sin/cos of twice the angle (a half turn is the same block)."""
    pos = env.scene['block'].data.root_pos_w.torch - env.scene.env_origins
    yaw = block_yaw(env)
    return torch.cat((pos, torch.sin(2 * yaw)[:, None], torch.cos(2 * yaw)[:, None]), dim=1)


def ee_pos(env):
    return env.scene['ee_frame'].data.target_pos_w.torch[:, 0, :] - env.scene.env_origins


def block_from_ee(env):
    return env.scene['block'].data.root_pos_w.torch - env.scene['ee_frame'].data.target_pos_w.torch[:, 0, :]


def reach_reward(env, std):
    return 1 - torch.tanh(torch.linalg.vector_norm(block_from_ee(env), dim=1) / std)


def tool_axes(env):
    """Columns of the grasp frame in the world: x is the jaws' closing direction, z the fingers' direction (sign
    either way)."""
    return matrix_from_quat(env.scene['ee_frame'].data.target_quat_w.torch[:, 0, :])


def pointing_down_reward(env, std):
    """Fingers vertical, weighted by closeness to the block so it only matters on the way down."""
    return tool_axes(env)[:, 2, 2].abs() * reach_reward(env, std)


def jaw_across_reward(env, std):
    """Jaws closing across the block's short side, as the manipulator's top-down grasp does."""
    jaw = tool_axes(env)[:, :2, 0]
    jaw = jaw / jaw.norm(dim=1, keepdim=True).clamp_min(1e-6)
    yaw = block_yaw(env)
    short = torch.stack((-torch.sin(yaw), torch.cos(yaw)), dim=1)
    return (jaw * short).sum(dim=1).abs() * reach_reward(env, std)


def lowest_corner(env):
    """Height of the block's lowest corner above the floor: zero while any edge still rests on it."""
    block = env.scene['block'].data
    r = matrix_from_quat(block.root_quat_w.torch)
    half = torch.tensor(BLOCK_SIZE, device=env.device) / 2
    centre = block.root_pos_w.torch[:, 2] - env.scene.env_origins[:, 2]
    return centre - (r[:, 2, :].abs() * half).sum(dim=1)


def held(env):
    """Closing across the block between the jaws. Stricter than block_grasped, which also passes with the jaws open."""
    closing = env.action_manager.action[:, -1] < 0
    q = gripper_angle(env)[:, 0]
    near = torch.linalg.vector_norm(block_from_ee(env), dim=1) < GRASP_DISTANCE
    return closing & near & (q > HELD_GRIPPER_RANGE[0]) & (q < HELD_GRIPPER_RANGE[1])


def lift_reward(env, height):
    """How far the held block's lowest corner is up, up to ``height``. Measuring the lowest corner keeps the teacher
    from earning it by wedging one edge of the block up while the other stays on the floor."""
    return torch.clamp(lowest_corner(env), 0.0, height) / height * held(env).float()


def lifted(env):
    up = env.scene['block'].data.root_pos_w.torch[:, 2] - env.scene.env_origins[:, 2] - BLOCK_SIZE[2] / 2
    return (up > LIFT_HEIGHT) & (lowest_corner(env) > LIFTED_CORNER) & held(env)


def remember_block_start(env, env_ids):
    if not hasattr(env, 'block_start_xy'):
        env.block_start_xy = torch.zeros(env.num_envs, 2, device=env.device)
    env.block_start_xy[env_ids] = (env.scene['block'].data.root_pos_w.torch - env.scene.env_origins)[env_ids, :2]


def block_carried(env):
    """How far the held block has been carried sideways from where it was put: the real policy lifts straight up.
    Counting only while held keeps the teacher from shying away from touching the block."""
    xy = (env.scene['block'].data.root_pos_w.torch - env.scene.env_origins)[:, :2]
    return torch.linalg.vector_norm(xy - env.block_start_xy, dim=1) * held(env).float()


def held_reward(env):
    return held(env).float()


def lifted_reward(env):
    return lifted(env).float()


def block_tipped(env):
    """The block is on a short face or rolled: its top is no longer level."""
    q = env.scene['block'].data.root_quat_w.torch  # x, y, z, w
    x, y = q[:, 0], q[:, 1]
    return ((1 - 2 * (x ** 2 + y ** 2)).abs() < 0.9).float()


@configclass
class TeacherObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        joint_pos = ObsTerm(func=mdp.joint_pos, params={'asset_cfg': ARM})
        joint_vel = ObsTerm(func=mdp.joint_vel, params={'asset_cfg': ARM})
        gripper = ObsTerm(func=gripper_angle)
        ee = ObsTerm(func=ee_pos)
        block = ObsTerm(func=block_in_base)
        to_block = ObsTerm(func=block_from_ee)
        actions = ObsTerm(func=mdp.last_action)

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


@configclass
class TeacherActionsCfg:
    # Bounded joint steps (with clip_actions) keep the motion smooth enough to be imitated by the VLA; it is still
    # about twice the real arm's speed, which record_teacher.py stretches out.
    arm_action = mdp.RelativeJointPositionActionCfg(asset_name='robot', joint_names=ARM_JOINTS[:5], scale=0.08,
                                                    use_zero_offset=True)
    gripper_action = mdp.BinaryJointPositionActionCfg(asset_name='robot', joint_names=['gripper'],
                                                      open_command_expr={'gripper': GRIPPER_OPEN},
                                                      close_command_expr={'gripper': GRIPPER_CLOSE})


@configclass
class TeacherEventCfg:
    reset_all = EventTerm(func=mdp.reset_scene_to_default, mode='reset', params={'reset_joint_targets': True})
    reset_arm = EventTerm(func=reset_arm, mode='reset')
    place_block = EventTerm(func=place_block, mode='reset', params={'pose_range': POSE_RANGE})
    remember_block_start = EventTerm(func=remember_block_start, mode='reset')


@configclass
class TeacherRewardsCfg:
    reach = RewTerm(func=reach_reward, params={'std': 0.1}, weight=1.0)
    reach_fine = RewTerm(func=reach_reward, params={'std': 0.02}, weight=1.0)
    pointing_down = RewTerm(func=pointing_down_reward, params={'std': 0.1}, weight=0.5)
    jaw_across = RewTerm(func=jaw_across_reward, params={'std': 0.1}, weight=0.5)
    held = RewTerm(func=held_reward, weight=2.0)
    lift = RewTerm(func=lift_reward, params={'height': 0.08}, weight=20.0)
    lifted = RewTerm(func=lifted_reward, weight=10.0)
    tipped = RewTerm(func=block_tipped, weight=-1.0)
    carried = RewTerm(func=block_carried, weight=-20.0)
    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-1e-3)
    joint_vel = RewTerm(func=mdp.joint_vel_l2, weight=-1e-4, params={'asset_cfg': ARM})
    # Without it the teacher grasps with the shoulder and wrist pressed against their limits, a pose that cannot lift
    # without tilting the block and that strains the real servos.
    joint_limits = RewTerm(func=mdp.joint_pos_limits, weight=-1.0, params={'asset_cfg': ARM})


@configclass
class TeacherTerminationsCfg:
    # No termination on success: ending the episode would cut off the reward for holding the block up.
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    block_dropping = DoneTerm(func=mdp.root_height_below_minimum,
                              params={'minimum_height': -0.05, 'asset_cfg': SceneEntityCfg('block')})


@configclass
class PickBlockTeacherEnvCfg(PickBlockEnvCfg):
    observations = TeacherObservationsCfg()
    actions = TeacherActionsCfg()
    events = TeacherEventCfg()
    rewards = TeacherRewardsCfg()
    terminations = TeacherTerminationsCfg()

    def __post_init__(self):
        super().__post_init__()
        self.without_cameras()
        self.scene.num_envs = 1024
        self.scene.env_spacing = 1.0
        # Replicated physics blows up this robot's joints within a few steps even with no action.
        self.scene.replicate_physics = False
        self.episode_length_s = 8.0
        # joint_limits penalizes the outer tenth of each joint's range.
        self.scene.robot.soft_joint_pos_limit_factor = 0.9
        self.sim.physics.gpu_found_lost_aggregate_pairs_capacity = 1024 * 1024 * 4
        self.sim.physics.gpu_total_aggregate_pairs_capacity = 16 * 1024


@configclass
class PickBlockTeacherPlayEnvCfg(PickBlockTeacherEnvCfg):
    """For recording the teacher: a Kit camera far out, aimed at the centre of the env grid."""

    def __post_init__(self):
        super().__post_init__()
        from isaaclab_visualizers.kit import KitVisualizerCfg
        # play.py records from the first visualizer; env_cfg.viewer is no longer forwarded to it.
        self.sim.visualizer_cfgs = [KitVisualizerCfg(headless=True, origin_type='world',
                                                     eye=(3.8, -3.8, 3.2), lookat=(0.0, 0.0, 0.0))]


@configclass
class PickBlockTeacherPPOCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 3000
    save_interval = 100
    experiment_name = 'diegobot_pick_block_teacher'
    # Unclipped, the policy learns huge joint steps and presses joints against their limits to squeeze the block.
    clip_actions = 1.0
    actor = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation='elu', obs_normalization=True,
                             distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=1.0))
    critic = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation='elu', obs_normalization=True)
    algorithm = RslRlPpoAlgorithmCfg(value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2,
                                     entropy_coef=0.006, num_learning_epochs=5, num_mini_batches=4,
                                     learning_rate=1.0e-4, schedule='adaptive', gamma=0.98, lam=0.95,
                                     desired_kl=0.01, max_grad_norm=1.0)
