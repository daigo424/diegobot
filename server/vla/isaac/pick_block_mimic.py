"""Isaac Lab Mimic configuration of the pick-block task; the environment class is in pick_block_mimic_env.py.

Actions stay as absolute joint angles, like the real recordings, so the replayed source episodes behave exactly as
recorded; Mimic's end-effector poses are converted to and from joint angles with the URDF's kinematics.
Importable without the simulation app, as Isaac Lab loads task configs before starting it.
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
        # State-only for now: annotation and generation do not need the cameras, which slow every step.
        self.without_cameras()
        self.datagen_config.name = 'pick_block'
        self.datagen_config.generation_guarantee = True
        self.datagen_config.generation_keep_failed = False
        self.datagen_config.generation_num_trials = 10
        # Approach and lift come from the same source episode, so the grasp is carried out the way it was shown.
        self.datagen_config.generation_select_src_per_subtask = False
        self.datagen_config.generation_transform_first_robot_pose = False
        self.datagen_config.generation_interpolate_from_last_target_pose = True
        self.datagen_config.seed = 1
        common = dict(object_ref='block', selection_strategy='nearest_neighbor_object',
                      selection_strategy_kwargs={'nn_k': 3}, action_noise=0.003, num_interpolation_steps=5,
                      num_fixed_steps=0, apply_noise_during_interpolation=False)
        self.subtask_configs[EEF] = [
            # The grasp signal turns on while the jaw is still closing; carry on until it has closed.
            SubTaskConfig(subtask_term_signal='grasp', subtask_term_offset_range=(10, 15),
                          description='Approach and grasp the block', **common),
            SubTaskConfig(subtask_term_signal=None, subtask_term_offset_range=(0, 0),
                          description='Lift the block', **common),
        ]


@configclass
class PickBlockMimicVisualEnvCfg(PickBlockMimicEnvCfg):
    """Generation with the head and wrist images recorded every step and the look varied per episode.

    The images are recorded while generating, not by replaying later: a replay in a different number of envs runs
    the physics slightly differently and marginal grasps then fail. DIEGOBOT_LIGHT sets the dome light intensity
    of one generation run, as the light is shared by all envs.
    """

    def __post_init__(self):
        super().__post_init__()
        self.scene.head_camera = head_camera()
        self.scene.wrist_camera = wrist_camera()
        # Without a render after each reset, the first image of an episode is the last one of the previous episode.
        self.rerender_on_reset = True
        # Each env's floor is as wide as the env spacing; the head camera sees the edge of a narrower one.
        self.scene.env_spacing = 4.0
        self.observations.policy.head_rgb = ObsTerm(func=head_image)
        self.observations.policy.wrist_rgb = ObsTerm(func=wrist_image)
        self.events.randomize_look = EventTerm(
            func=randomize_look, mode='reset',
            params={'tile_range': (0.6, 2.0), 'block_gain_range': (0.75, 1.3), 'block_tint_range': (0.85, 1.15)})
        if os.environ.get('DIEGOBOT_LIGHT'):
            self.scene.dome_light.spawn.intensity = float(os.environ['DIEGOBOT_LIGHT'])
        self.datagen_config.name = 'pick_block_visual'

