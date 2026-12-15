"""Registers the diegobot tasks with gym without loading them, for Isaac Lab scripts' ``--external_callback``.

Put this folder on PYTHONPATH and pass ``--external_callback diegobot_tasks.register``.
"""

import gymnasium as gym

MIMIC_TASK_ID = 'Diegobot-PickBlock-Joint-Mimic-v0'
# Same task with the head and wrist images recorded and the look varied per episode.
MIMIC_VISUAL_TASK_ID = 'Diegobot-PickBlock-Joint-Mimic-Visual-v0'
# The pick task without cameras, with rewards, for training a PPO teacher.
TEACHER_TASK_ID = 'Diegobot-PickBlock-Teacher-v0'
# The same task with a camera that sees every env, for recording the teacher with play.py --video.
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
