"""diegobotが積み木をつかむIsaac Labの課題(manager-based)。Isaac Lab Mimicが記録・再生できる形にしている。

ロボットの土台は各環境の原点に固定するので、環境の中の座標はbase_footprintの座標と同じになる。
シミュレーターのアプリが起動してから(`launch_simulation`の後に)importする。
"""

import math
import os
import sys
from pathlib import Path

import gymnasium as gym
import isaaclab.envs.mdp as mdp
import torch
from isaaclab.envs import ManagerBasedRLEnvCfg
from isaaclab.envs.mdp.recorders.recorders_cfg import ActionStateRecorderManagerCfg
from isaaclab.managers import DatasetExportMode
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationGroupCfg as ObsGroup
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.managers import SceneEntityCfg
from isaaclab.managers import TerminationTermCfg as DoneTerm
from isaaclab.sensors.frame_transformer.frame_transformer_cfg import FrameTransformerCfg, OffsetCfg
from isaaclab.utils import configclass
from isaaclab_physx.physics import PhysxCfg
from isaaclab_tasks.contrib.stack.mdp.observations import ee_frame_pos, ee_frame_quat

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from diegobot_scene import (  # noqa: E402
    ARM_JOINTS, BASE, BLOCK_BLUE, BLOCK_SIZE, GRIPPER_LINK, DiegobotSceneCfg, block_shader, camera_rgb, dress_scene,
    floor_texture, floor_textures, robot_cfg, yaw_quat)

REPO = Path(__file__).resolve().parents[3]
ROBOT_USD = REPO / 'data/vla/isaac/diegobot/diegobot.usd/robot/robot.usda'
TEXTURES = REPO / 'data/vla/isaac/textures/nvidia'
TASK_ID = 'Diegobot-PickBlock-Joint-v0'
ARM = SceneEntityCfg('robot', joint_names=ARM_JOINTS, preserve_order=True)

# 何も挟まなければ、指はこの範囲より先まで閉じる。積み木を挟むと、そのずっと手前で止まる。
GRASP_GRIPPER_RANGE = (-0.05, 0.8)
GRASP_DISTANCE = 0.04
LIFT_HEIGHT = 0.04


def dress(env, env_ids, floor, tile, yaw):
    env.floors = dress_scene(env.sim.stage, env.num_envs, floor_texture(TEXTURES, floor), tile, yaw,
                             floor_size=env.scene.cfg.env_spacing)


def randomize_look(env, env_ids, tile_range, block_gain_range, block_tint_range):
    """床の画像・模様の回転と大きさ・積み木の色を、リセットする環境だけ、エピソードごとに変える。

    Isaac Labの見た目を変えるイベントは全部の環境の色を一度に変えるので、エピソードの途中の環境まで見た目が変わってしまう。
    """
    if not hasattr(env, 'look_textures'):
        env.look_textures = floor_textures(TEXTURES)
    if isinstance(env_ids, slice):
        env_ids = range(env.num_envs)[env_ids]
    from pxr import Gf

    def uniform(lo, hi):
        return lo + (hi - lo) * torch.rand(()).item()

    for i in (int(e) for e in env_ids):
        texture = env.look_textures[torch.randint(len(env.look_textures), ()).item()]
        env.floors[i].set(texture, uniform(*tile_range), uniform(0.0, 2 * math.pi))
        shader = block_shader(env.sim.stage, i)
        if shader is not None:
            gain = uniform(*block_gain_range)
            tint = [uniform(*block_tint_range) for _ in range(3)]
            shader.GetInput('diffuseColor').Set(Gf.Vec3f(*[min(1.0, c * gain * t) for c, t in zip(BLOCK_BLUE, tint)]))


def joint_ids(robot, names):
    return robot.find_joints(names, preserve_order=True)[0]


def reset_arm(env, env_ids):
    """操作のスクリプトが`env.arm_start`(リーダーの姿勢)を入れていればそこから、無ければ既定の姿勢からアームを始める。"""
    robot = env.scene['robot']
    ids = joint_ids(robot, ARM_JOINTS)
    pos = robot.data.default_joint_pos.torch[env_ids][:, ids].clone()
    start = getattr(env, 'arm_start', None)
    if start is not None:
        pos[:] = start
    robot.write_joint_position_to_sim_index(position=pos, joint_ids=ids, env_ids=env_ids)
    robot.write_joint_velocity_to_sim_index(velocity=torch.zeros_like(pos), joint_ids=ids, env_ids=env_ids)
    robot.set_joint_position_target_index(target=pos, joint_ids=ids, env_ids=env_ids)


# base_footprintでの車体の前の端。積み木は端が車体に触れてもよいが、指は長い面を挟むので、
# 長い面と車体の間には指が入る隙間が要る。
CHASSIS_FRONT_X = 0.069
JAW_ROOM = 0.012


def random_block_pose(pose_range):
    """pose_rangeの中から、車体に重ならず、指を閉じる隙間もある(x, y, yaw)を選ぶ。"""
    while True:
        x, y, yaw = (lo + (hi - lo) * float(torch.rand(1)) for lo, hi in
                     (pose_range['x'], pose_range['y'], pose_range['yaw']))
        reach_back = BLOCK_SIZE[0] / 2 * abs(math.cos(yaw)) + BLOCK_SIZE[1] / 2 * abs(math.sin(yaw))
        jaw_back = (BLOCK_SIZE[1] / 2 + JAW_ROOM) * abs(math.sin(yaw))
        if x - reach_back >= CHASSIS_FRONT_X + 0.002 and x - jaw_back >= CHASSIS_FRONT_X:
            return x, y, yaw


def place_block(env, env_ids, pose_range):
    """再生や計画のスクリプトが`env.block_start`を入れていればそこへ、無ければランダムな位置に積み木を置く。

    `env.block_start`は、全部の環境で同じ(x, y, yaw)か、環境の番号ごとの辞書。
    """
    start = getattr(env, 'block_start', None)
    if isinstance(env_ids, slice):
        env_ids = torch.arange(env.num_envs, device=env.device)[env_ids]
    if start is None:
        starts = [random_block_pose(pose_range) for _ in env_ids]
    else:
        starts = [start[int(i)] if isinstance(start, dict) else start for i in env_ids]
    pose = torch.tensor([[x, y, BLOCK_SIZE[2] / 2, *yaw_quat(yaw)] for x, y, yaw in starts], device=env.device)
    pose[:, :3] += env.scene.env_origins[env_ids]
    block = env.scene['block']
    block.write_root_pose_to_sim_index(root_pose=pose, env_ids=env_ids)
    block.write_root_velocity_to_sim_index(root_velocity=torch.zeros(len(env_ids), 6, device=env.device),
                                           env_ids=env_ids)


def record_successes(env_cfg, dataset, keep_failed=False):
    """save_episodeに渡したエピソードの、始めの状態・アクション・状態・ポリシーの観測を記録する。

    成功はデータセットへ入れ、keep_failedなら失敗を<dataset>_failed.hdf5へ入れる。途中で打ち切られたエピソードは、
    自動では書かない。
    """
    env_cfg.recorders = ActionStateRecorderManagerCfg()
    env_cfg.recorders.dataset_export_dir_path = os.path.dirname(os.path.abspath(dataset))
    env_cfg.recorders.dataset_filename = os.path.splitext(os.path.basename(dataset))[0]
    if keep_failed:
        env_cfg.recorders.dataset_export_mode = DatasetExportMode.EXPORT_SUCCEEDED_FAILED_IN_SEPARATE_FILES
        env_cfg.recorders.export_in_record_pre_reset = False
    else:
        env_cfg.recorders.dataset_export_mode = DatasetExportMode.EXPORT_SUCCEEDED_ONLY
    os.makedirs(env_cfg.recorders.dataset_export_dir_path, exist_ok=True)


def save_episode(env, success, env_index=0):
    env.recorder_manager.record_pre_reset([env_index], force_export_or_skip=False)
    env.recorder_manager.set_success_to_episodes([env_index],
                                                 torch.tensor([[success]], dtype=torch.bool, device=env.device))
    env.recorder_manager.export_episodes([env_index])


def save_success(env, env_index=0):
    save_episode(env, True, env_index)


def head_image(env):
    return camera_rgb(env.scene, 'head_camera')


def wrist_image(env):
    return camera_rgb(env.scene, 'wrist_camera')


def block_pose(env):
    block = env.scene['block']
    return torch.cat((block.data.root_pos_w.torch - env.scene.env_origins, block.data.root_quat_w.torch), dim=1)


def gripper_angle(env):
    robot = env.scene['robot']
    return robot.data.joint_pos.torch[:, joint_ids(robot, ['gripper'])]


def block_grasped(env):
    block = env.scene['block'].data.root_pos_w.torch
    ee = env.scene['ee_frame'].data.target_pos_w.torch[:, 0, :]
    q = gripper_angle(env)[:, 0]
    near = torch.linalg.vector_norm(block - ee, dim=1) < GRASP_DISTANCE
    return near & (q > GRASP_GRIPPER_RANGE[0]) & (q < GRASP_GRIPPER_RANGE[1])


def block_lifted(env):
    z = env.scene['block'].data.root_pos_w.torch[:, 2] - env.scene.env_origins[:, 2]
    return (z > BLOCK_SIZE[2] / 2 + LIFT_HEIGHT) & block_grasped(env)


@configclass
class PickBlockSceneCfg(DiegobotSceneCfg):
    robot = robot_cfg(ROBOT_USD)
    # 指先の間のつかむ点(URDFのgripper_frame_link)を、base_linkから測ったもの。
    ee_frame = FrameTransformerCfg(
        prim_path=BASE,
        target_frames=[FrameTransformerCfg.FrameCfg(
            prim_path=GRIPPER_LINK, name='end_effector',
            offset=OffsetCfg(pos=(-0.0079, -0.000218, -0.0981274), rot=(0.0, 1.0, 0.0, 0.0)))],
    )


@configclass
class ActionsCfg:
    # 関節の目標は絶対角度[rad]。実機の記録のリーダーの角度と同じ。
    arm_action = mdp.JointPositionActionCfg(asset_name='robot', joint_names=ARM_JOINTS[:5], scale=1.0,
                                            use_default_offset=False)
    gripper_action = mdp.JointPositionActionCfg(asset_name='robot', joint_names=['gripper'], scale=1.0,
                                                use_default_offset=False)


@configclass
class ObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        # 直前に出したアクション(関節とグリッパーの目標の角度)。
        actions = ObsTerm(func=mdp.last_action)
        # 今の関節角度[rad]。グリッパーも含む。
        joint_pos = ObsTerm(func=mdp.joint_pos, params={'asset_cfg': ARM})
        # 今の関節の速さ[rad/s]。グリッパーも含む。
        joint_vel = ObsTerm(func=mdp.joint_vel, params={'asset_cfg': ARM})
        # つかむ点(指先の間)の位置[m]。Mimicが手先の姿勢を読むのに使う。
        eef_pos = ObsTerm(func=ee_frame_pos)
        # つかむ点の向き(クォータニオン)。eef_posと一緒にMimicが使う。
        eef_quat = ObsTerm(func=ee_frame_quat)
        # グリッパーの角度[rad]。
        gripper_pos = ObsTerm(func=gripper_angle)
        # 積み木の位置と向き(クォータニオン)。シミュレーターだから分かる正解の値。
        block = ObsTerm(func=block_pose)

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = False

    @configclass
    class SubtaskCfg(ObsGroup):
        # 積み木をつかんだか。Mimicが「近づいてつかむ」と「持ち上げる」の区切りを知るのに使う。
        grasp = ObsTerm(func=block_grasped)

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = False

    policy: PolicyCfg = PolicyCfg()
    subtask_terms: SubtaskCfg = SubtaskCfg()


@configclass
class EventCfg:
    # シミュレーションの開始前に1回だけ、ロボットに実機の色を塗り、床を敷く。
    dress = EventTerm(func=dress, mode='prestartup', params={'floor': 'Ash_Planks', 'tile': 1.2, 'yaw': 1.5708})
    # エピソードの始めに、ロボットと積み木を既定の状態(位置・速度・関節の目標)へ戻す。
    reset_all = EventTerm(func=mdp.reset_scene_to_default, mode='reset', params={'reset_joint_targets': True})
    # アームを始めの姿勢にする。リーダーの姿勢が渡されていれば、それに合わせる。
    reset_arm = EventTerm(func=reset_arm, mode='reset')
    # 積み木を置く。位置が渡されていなければ、範囲の中からランダムに選ぶ。
    # base_footprintでの積み木の中心とyaw(0は長い辺がx軸の向き。半回転しても同じ積み木になる)。
    place_block = EventTerm(
        func=place_block, mode='reset',
        params={'pose_range': {'x': (0.08, 0.22), 'y': (0.04, 0.16), 'z': (BLOCK_SIZE[2] / 2, BLOCK_SIZE[2] / 2),
                               'yaw': (-math.pi / 2, math.pi / 2)}},
    )


@configclass
class TerminationsCfg:
    # 決めた長さの時間が過ぎたら終わる。time_out=Trueで、失敗ではなく時間切れだと伝える。
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    # 積み木が床より下へ抜け落ちたら終わる(物理の計算が乱れたときなど)。
    block_dropping = DoneTerm(func=mdp.root_height_below_minimum,
                              params={'minimum_height': -0.05, 'asset_cfg': SceneEntityCfg('block')})
    # 積み木をつかんだまま、決めた高さより上へ持ち上げたら成功として終わる。
    success = DoneTerm(func=block_lifted)


@configclass
class PickBlockEnvCfg(ManagerBasedRLEnvCfg):
    scene = PickBlockSceneCfg(num_envs=1, env_spacing=2.0, replicate_physics=False)
    observations = ObservationsCfg()
    actions = ActionsCfg()
    events = EventCfg()
    terminations = TerminationsCfg()
    commands = None
    rewards = None
    curriculum = None

    def __post_init__(self):
        # 物理の計算は120Hz、制御は30Hz。実機の操作は50Hzでリーダーに従い、記録は15fpsで残している。
        self.sim.dt = 1.0 / 120.0
        self.decimation = 4
        self.sim.render_interval = self.decimation
        self.episode_length_s = 60.0
        self.sim.physics = PhysxCfg(
            bounce_threshold_velocity=0.01,
            friction_correlation_distance=0.00625,
            # 位置で動かす指が積み木を突き抜ける前に、触れた力で指が止まるようにする。
            solve_articulation_contact_last=True,
        )
        self.viewer.eye = (-0.35, -0.45, 0.75)
        self.viewer.lookat = (0.25, 0.05, 0.0)

    def without_cameras(self):
        self.scene.head_camera = None
        self.scene.wrist_camera = None
        return self


gym.register(id=TASK_ID, entry_point='isaaclab.envs:ManagerBasedRLEnv',
             kwargs={'env_cfg_entry_point': f'{__name__}:PickBlockEnvCfg'}, disable_env_checker=True)
