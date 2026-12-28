"""diegobotの課題を、中身を読み込まずにgymへ登録する。Isaac Labのスクリプトの`--external_callback`から使う。

このフォルダをPYTHONPATHに入れ、`--external_callback diegobot_tasks.register`を渡す。
"""

import gymnasium as gym

MIMIC_TASK_ID = 'Diegobot-PickBlock-Joint-Mimic-v0'
# 同じ課題で、頭部・手首カメラの画像も記録し、見た目をエピソードごとに変える。
MIMIC_VISUAL_TASK_ID = 'Diegobot-PickBlock-Joint-Mimic-Visual-v0'
# カメラ無し・報酬ありのつかむ課題。PPOの先生を学習するときに使う。
TEACHER_TASK_ID = 'Diegobot-PickBlock-Teacher-v0'
# 同じ課題に、全部の環境が写るカメラを足したもの。play.py --videoで先生の動画を撮るときに使う。
TEACHER_PLAY_TASK_ID = 'Diegobot-PickBlock-Teacher-Play-v0'


def register():
    if MIMIC_TASK_ID not in gym.registry:
        gym.register(id=MIMIC_TASK_ID, entry_point='pick_block_mimic_env:PickBlockMimicEnv',
                     kwargs={'env_cfg_entry_point': 'pick_block_mimic:PickBlockMimicEnvCfg'},
                     disable_env_checker=True)
    if MIMIC_VISUAL_TASK_ID not in gym.registry:
        gym.register(id=MIMIC_VISUAL_TASK_ID, entry_point='pick_block_mimic_env:PickBlockMimicEnv',
                     kwargs={'env_cfg_entry_point': 'pick_block_mimic:PickBlockMimicVisualEnvCfg'},
                     disable_env_checker=True)
    if TEACHER_TASK_ID not in gym.registry:
        gym.register(id=TEACHER_TASK_ID, entry_point='isaaclab.envs:ManagerBasedRLEnv',
                     kwargs={'env_cfg_entry_point': 'pick_block_rl:PickBlockTeacherEnvCfg',
                             'rsl_rl_cfg_entry_point': 'pick_block_rl:PickBlockTeacherPPOCfg'},
                     disable_env_checker=True)
    if TEACHER_PLAY_TASK_ID not in gym.registry:
        gym.register(id=TEACHER_PLAY_TASK_ID, entry_point='isaaclab.envs:ManagerBasedRLEnv',
                     kwargs={'env_cfg_entry_point': 'pick_block_rl:PickBlockTeacherPlayEnvCfg',
                             'rsl_rl_cfg_entry_point': 'pick_block_rl:PickBlockTeacherPPOCfg'},
                     disable_env_checker=True)
    return []
