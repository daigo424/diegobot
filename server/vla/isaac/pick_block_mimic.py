"""積み木をつかむ課題の、Isaac Lab Mimicの設定。環境のクラスはpick_block_mimic_env.pyにある。

アクションは実機の記録と同じ絶対の関節角度のままにし、元のエピソードを再生すると記録したとおりに動くようにする。
Mimicが使う手先の姿勢とは、URDFの運動学で相互に変換する。
Isaac Labはシミュレーターのアプリを起動する前に課題の設定を読むので、アプリ無しでもimportできるようにしている。
"""

import os
import sys

from isaaclab.envs.mimic_env_cfg import MimicEnvCfg, SubTaskConfig
from isaaclab.managers import EventTermCfg as EventTerm
from isaaclab.managers import ObservationTermCfg as ObsTerm
from isaaclab.utils import configclass

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from diegobot_scene import head_camera, wrist_camera  # noqa: E402
from pick_block_env import PickBlockEnvCfg, head_image, randomize_look, wrist_image  # noqa: E402

EEF = 'diegobot'


@configclass
class PickBlockMimicEnvCfg(PickBlockEnvCfg, MimicEnvCfg):
    class_type: type | str = 'pick_block_mimic_env:PickBlockMimicEnv'

    def __post_init__(self):
        super().__post_init__()
        # 今は状態だけを使う。注釈付けと生成にカメラは要らず、あると毎ステップ遅くなる。
        self.without_cameras()
        self.datagen_config.name = 'pick_block'
        self.datagen_config.generation_guarantee = True
        self.datagen_config.generation_keep_failed = False
        self.datagen_config.generation_num_trials = 10
        # 近づく所と持ち上げる所を同じ元のエピソードから取り、つかみ方を見本のとおりにする。
        self.datagen_config.generation_select_src_per_subtask = False
        self.datagen_config.generation_transform_first_robot_pose = False
        self.datagen_config.generation_interpolate_from_last_target_pose = True
        self.datagen_config.seed = 1
        common = dict(object_ref='block', selection_strategy='nearest_neighbor_object',
                      selection_strategy_kwargs={'nn_k': 3}, action_noise=0.003, num_interpolation_steps=5,
                      num_fixed_steps=0, apply_noise_during_interpolation=False)
        self.subtask_configs[EEF] = [
            # つかんだ信号は指が閉じている途中で出るので、閉じきるまで続ける。
            SubTaskConfig(subtask_term_signal='grasp', subtask_term_offset_range=(10, 15),
                          description='Approach and grasp the block', **common),
            SubTaskConfig(subtask_term_signal=None, subtask_term_offset_range=(0, 0),
                          description='Lift the block', **common),
        ]


@configclass
class PickBlockMimicVisualEnvCfg(PickBlockMimicEnvCfg):
    """頭部・手首カメラの画像を毎ステップ記録し、見た目をエピソードごとに変えながら生成する。

    画像は後で再生して付けず、生成しながら記録する。環境の数が違うと物理の計算が少し変わり、ぎりぎりでつかめたものが
    再生では失敗するため。照明は全部の環境で共通なので、1回の生成の明るさをDIEGOBOT_LIGHTで決める。
    """

    def __post_init__(self):
        super().__post_init__()
        self.scene.head_camera = head_camera()
        self.scene.wrist_camera = wrist_camera()
        # リセットのたびに描き直さないと、エピソードの最初の画像が、前のエピソードの最後の画像になる。
        self.rerender_on_reset = True
        # 床の広さは環境の間隔と同じ。狭いと、床の端が頭部カメラに写る。
        self.scene.env_spacing = 4.0
        # 頭部カメラのカラー画像。VLAの学習データの入力になる。
        self.observations.policy.head_rgb = ObsTerm(func=head_image)
        # 手首カメラのカラー画像。VLAの学習データの入力になる。
        self.observations.policy.wrist_rgb = ObsTerm(func=wrist_image)
        # エピソードの始めに、床の画像・模様の大きさと向き・積み木の色をランダムに変える。実機の見た目の違いに強くするため。
        self.events.randomize_look = EventTerm(
            func=randomize_look, mode='reset',
            params={'tile_range': (0.6, 2.0), 'block_gain_range': (0.75, 1.3), 'block_tint_range': (0.85, 1.15)})
        if os.environ.get('DIEGOBOT_LIGHT'):
            self.scene.dome_light.spawn.intensity = float(os.environ['DIEGOBOT_LIGHT'])
        self.datagen_config.name = 'pick_block_visual'

