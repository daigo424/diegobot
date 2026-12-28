"""積み木をつかむ動きを強化学習(PPO)で覚える「先生」。つかむ課題からカメラを外し、報酬と多数の環境を足したもの。

先生は積み木の位置を直接受け取る。その動きを後でカメラ付きで再生し、VLAの学習データにする。
シミュレーターのアプリが起動してからimportする(Isaac Labの学習スクリプトが`diegobot_tasks.register`で登録する)。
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
# 積み木を挟んで閉じると、指はこの範囲で止まる。下回れば指先で端をつまんでいるだけ、上回れば指が開いている。
HELD_GRIPPER_RANGE = (0.18, 0.5)
# 持ち上げたとみなす、積み木の一番低い角の床からの高さ。指の間で傾いてぶら下がっていても数える。
LIFTED_CORNER = 0.02
# 実機で評価する位置より広くし、車体のすぐ前の位置も先生に覚えさせる。
POSE_RANGE = {'x': (0.08, 0.22), 'y': (0.0, 0.18), 'yaw': (-math.pi / 2, math.pi / 2)}


def block_yaw(env):
    q = env.scene['block'].data.root_quat_w.torch  # x, y, z, w
    x, y, z, w = q.unbind(1)
    return torch.atan2(2 * (w * z + x * y), 1 - 2 * (y ** 2 + z ** 2))


def block_in_base(env):
    """base_footprintでの積み木の中心と、yawを2倍した角度のsin・cos(半回転しても同じ積み木なので、同じ値になる)。"""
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
    """つかむ点の座標軸を、世界座標で表したもの。xは指が閉じる向き、zは指が伸びる向き(正負はどちらもありうる)。"""
    return matrix_from_quat(env.scene['ee_frame'].data.target_quat_w.torch[:, 0, :])


def pointing_down_reward(env, std):
    """指が縦を向いているほど高い報酬。積み木に近いほど強く効かせ、下ろすときにだけ意味を持つようにする。"""
    return tool_axes(env)[:, 2, 2].abs() * reach_reward(env, std)


def jaw_across_reward(env, std):
    """指が積み木の短い辺を挟む向きほど高い報酬。manipulatorが真上からつかむ向きと同じ。"""
    jaw = tool_axes(env)[:, :2, 0]
    jaw = jaw / jaw.norm(dim=1, keepdim=True).clamp_min(1e-6)
    yaw = block_yaw(env)
    short = torch.stack((-torch.sin(yaw), torch.cos(yaw)), dim=1)
    return (jaw * short).sum(dim=1).abs() * reach_reward(env, std)


def lowest_corner(env):
    """積み木の一番低い角の、床からの高さ。どこかの辺が床に付いている間は0。"""
    block = env.scene['block'].data
    r = matrix_from_quat(block.root_quat_w.torch)
    half = torch.tensor(BLOCK_SIZE, device=env.device) / 2
    centre = block.root_pos_w.torch[:, 2] - env.scene.env_origins[:, 2]
    return centre - (r[:, 2, :].abs() * half).sum(dim=1)


def held(env):
    """指を閉じる指令を出していて、積み木を挟んでいるか。指が開いていても通るblock_graspedより厳しい。"""
    closing = env.action_manager.action[:, -1] < 0
    q = gripper_angle(env)[:, 0]
    near = torch.linalg.vector_norm(block_from_ee(env), dim=1) < GRASP_DISTANCE
    return closing & near & (q > HELD_GRIPPER_RANGE[0]) & (q < HELD_GRIPPER_RANGE[1])


def lift_reward(env, height):
    """挟んだ積み木の一番低い角が上がった高さに応じた報酬(`height`で頭打ち)。

    一番低い角で測るのは、片方の辺を床に付けたまま、もう片方をこじ上げるだけで報酬を得るのを防ぐため。
    """
    return torch.clamp(lowest_corner(env), 0.0, height) / height * held(env).float()


def lifted(env):
    up = env.scene['block'].data.root_pos_w.torch[:, 2] - env.scene.env_origins[:, 2] - BLOCK_SIZE[2] / 2
    return (up > LIFT_HEIGHT) & (lowest_corner(env) > LIFTED_CORNER) & held(env)


def remember_block_start(env, env_ids):
    if not hasattr(env, 'block_start_xy'):
        env.block_start_xy = torch.zeros(env.num_envs, 2, device=env.device)
    env.block_start_xy[env_ids] = (env.scene['block'].data.root_pos_w.torch - env.scene.env_origins)[env_ids, :2]


def block_carried(env):
    """挟んだ積み木を、置いてあった所から横へ動かした距離。まっすぐ上へ持ち上げさせるために使う。

    挟んでいる間だけ数えるのは、先生が積み木に触れるのを避けるようにならないため。
    """
    xy = (env.scene['block'].data.root_pos_w.torch - env.scene.env_origins)[:, :2]
    return torch.linalg.vector_norm(xy - env.block_start_xy, dim=1) * held(env).float()


def held_reward(env):
    return held(env).float()


def lifted_reward(env):
    return lifted(env).float()


def block_tipped(env):
    """積み木が小さい面で立ったか、横に転がったか。上の面が水平でなくなったことで見る。"""
    q = env.scene['block'].data.root_quat_w.torch  # x, y, z, w
    x, y = q[:, 0], q[:, 1]
    return ((1 - 2 * (x ** 2 + y ** 2)).abs() < 0.9).float()


@configclass
class TeacherObservationsCfg:
    @configclass
    class PolicyCfg(ObsGroup):
        # 今の関節角度[rad]。グリッパーも含む。
        joint_pos = ObsTerm(func=mdp.joint_pos, params={'asset_cfg': ARM})
        # 今の関節の速さ[rad/s]。グリッパーも含む。
        joint_vel = ObsTerm(func=mdp.joint_vel, params={'asset_cfg': ARM})
        # グリッパーの角度[rad]。joint_posの最後の値と同じもの。
        gripper = ObsTerm(func=gripper_angle)
        # つかむ点(指先の間)の位置[m]。
        ee = ObsTerm(func=ee_pos)
        # 積み木の位置と向き。シミュレーターだから分かる正解の値で、実機のVLAには渡せない。
        block = ObsTerm(func=block_in_base)
        # つかむ点から積み木の中心への差(x, y, z)[m]。どちらへどれだけ動けばよいかが直接分かる。
        to_block = ObsTerm(func=block_from_ee)
        # 直前に出したアクション。急な変化への減点を避けられるよう、前に何を出したかを教える。
        actions = ObsTerm(func=mdp.last_action)

        def __post_init__(self):
            self.enable_corruption = False
            self.concatenate_terms = True

    policy: PolicyCfg = PolicyCfg()


@configclass
class TeacherActionsCfg:
    # 関節の1回の動きに上限を付け(clip_actionsと合わせて)、VLAが真似できるなめらかな動きにする。それでも実機の
    # アームより速いので、record_teacher.pyで時間を引き延ばす。
    arm_action = mdp.RelativeJointPositionActionCfg(asset_name='robot', joint_names=ARM_JOINTS[:5], scale=0.08,
                                                    use_zero_offset=True)
    gripper_action = mdp.BinaryJointPositionActionCfg(asset_name='robot', joint_names=['gripper'],
                                                      open_command_expr={'gripper': GRIPPER_OPEN},
                                                      close_command_expr={'gripper': GRIPPER_CLOSE})


@configclass
class TeacherEventCfg:
    # ロボットと積み木を既定の状態(位置・速度・関節の目標)へ戻す。
    reset_all = EventTerm(func=mdp.reset_scene_to_default, mode='reset', params={'reset_joint_targets': True})
    # アームを始めの姿勢にする。
    reset_arm = EventTerm(func=reset_arm, mode='reset')
    # 積み木を、範囲の中のランダムな位置と向きに置く。
    place_block = EventTerm(func=place_block, mode='reset', params={'pose_range': POSE_RANGE})
    # 置いた積み木の位置を覚える。報酬のcarriedが、横へ動いた距離を測るのに使うので、place_blockの後に行う。
    remember_block_start = EventTerm(func=remember_block_start, mode='reset')


@configclass
class TeacherRewardsCfg:
    # 毎ステップ、各項目の値にweightを掛けて足し、1ステップの時間を掛けたものが報酬になる。weightが正なら加点、負なら減点。

    # 【近づく】つかむ点が積み木に近いほど高い。広い範囲で効き、離れた所から近づかせる。
    reach = RewTerm(func=reach_reward, params={'std': 0.1}, weight=1.0)
    # 【近づく・仕上げ】同じ計算で、すぐ近くでだけ効く。最後の細かい位置合わせをさせる。
    reach_fine = RewTerm(func=reach_reward, params={'std': 0.02}, weight=1.0)
    # 【指を下に向ける】積み木の近くで、指が縦を向いているほど高い。真上からつかませる。
    pointing_down = RewTerm(func=pointing_down_reward, params={'std': 0.1}, weight=0.5)
    # 【指の向きを合わせる】積み木の近くで、指が短い辺を挟む向きになっているほど高い。
    jaw_across = RewTerm(func=jaw_across_reward, params={'std': 0.1}, weight=0.5)
    # 【挟む】指を閉じて積み木を挟んでいる間、毎ステップもらえる。
    held = RewTerm(func=held_reward, weight=2.0)
    # 【持ち上げる】挟んだまま、高く持ち上げるほど高い(上限あり)。加点の中で一番重い、この課題の中心。
    lift = RewTerm(func=lift_reward, params={'height': 0.08}, weight=20.0)
    # 【持ち上げきる】決めた高さより上で挟み続けている間、毎ステップもらえる。
    lifted = RewTerm(func=lifted_reward, weight=10.0)
    # 【減点: 倒す】積み木が立ったり横に転がったりして、上の面が水平でなくなっている間。
    tipped = RewTerm(func=block_tipped, weight=-1.0)
    # 【減点: 横へ運ぶ】挟んだ積み木を、始めの位置から横へ動かした距離の分。まっすぐ上へ持ち上げさせる。
    carried = RewTerm(func=block_carried, weight=-20.0)
    # 【減点: 急な変化】前のステップからアクションが大きく変わるほど。動きの震えを抑える。
    action_rate = RewTerm(func=mdp.action_rate_l2, weight=-1e-3)
    # 【減点: 速い動き】関節を速く動かすほど。
    joint_vel = RewTerm(func=mdp.joint_vel_l2, weight=-1e-4, params={'asset_cfg': ARM})
    # 【減点: 無理な姿勢】関節が動ける範囲の端に近づきすぎた分。
    # これが無いと、先生は肩と手首を動ける範囲の端に押し付けてつかむ。その姿勢では積み木を傾けずに持ち上げられず、
    # 実機ではサーボにも負担がかかる。
    joint_limits = RewTerm(func=mdp.joint_pos_limits, weight=-1.0, params={'asset_cfg': ARM})


@configclass
class TeacherTerminationsCfg:
    # 成功しても終わらせない。終わらせると、積み木を持ち上げ続ける報酬がそこで途切れる。

    # 決めた長さの時間が過ぎたら終わる。time_out=Trueで、失敗ではなく時間切れだとPPOに伝える。
    time_out = DoneTerm(func=mdp.time_out, time_out=True)
    # 積み木が床より下へ抜け落ちたら終わる(物理の計算が乱れたときなど)。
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
        # 物理の設定を環境の間で複製すると、このロボットではアクションが無くても、数ステップで関節の値が発散する。
        self.scene.replicate_physics = False
        self.episode_length_s = 8.0
        # 各関節の動ける範囲の端の方に入ると、joint_limitsが減点する。
        self.scene.robot.soft_joint_pos_limit_factor = 0.9
        self.sim.physics.gpu_found_lost_aggregate_pairs_capacity = 1024 * 1024 * 4
        self.sim.physics.gpu_total_aggregate_pairs_capacity = 16 * 1024


@configclass
class PickBlockTeacherPlayEnvCfg(PickBlockTeacherEnvCfg):
    """先生の動画を撮るための設定。離れた所から、並んだ環境の真ん中に向けたKitのカメラを使う。"""

    def __post_init__(self):
        super().__post_init__()
        from isaaclab_visualizers.kit import KitVisualizerCfg
        # play.pyは最初のビジュアライザーで録画する。env_cfg.viewerはもう渡されない。
        self.sim.visualizer_cfgs = [KitVisualizerCfg(headless=True, origin_type='world',
                                                     eye=(3.8, -3.8, 3.2), lookat=(0.0, 0.0, 0.0))]


@configclass
class PickBlockTeacherPPOCfg(RslRlOnPolicyRunnerCfg):
    num_steps_per_env = 24
    max_iterations = 3000
    save_interval = 100
    experiment_name = 'diegobot_pick_block_teacher'
    # 上限が無いと、ポリシーは関節を一度に大きく動かすことを覚え、動ける範囲の端に押し付けて積み木を挟むようになる。
    clip_actions = 1.0
    actor = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation='elu', obs_normalization=True,
                             distribution_cfg=RslRlMLPModelCfg.GaussianDistributionCfg(init_std=1.0))
    critic = RslRlMLPModelCfg(hidden_dims=[256, 128, 64], activation='elu', obs_normalization=True)
    algorithm = RslRlPpoAlgorithmCfg(value_loss_coef=1.0, use_clipped_value_loss=True, clip_param=0.2,
                                     entropy_coef=0.006, num_learning_epochs=5, num_mini_batches=4,
                                     learning_rate=1.0e-4, schedule='adaptive', gamma=0.98, lam=0.95,
                                     desired_kl=0.01, max_grad_norm=1.0)
