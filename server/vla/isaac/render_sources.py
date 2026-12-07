"""Replay recorded episodes (no images) with the head and wrist cameras and the varied look, and save the ones that
still lift the block, so the recordings themselves can be trained on like the episodes Mimic generates.

Each episode starts from its recorded arm angles and block pose and follows its recorded actions. Run with the
Isaac Lab Python environment, e.g.
    DIEGOBOT_LIGHT=500 python server/vla/isaac/render_sources.py data/vla/isaac/raw/pick_block_sim.hdf5 \
        --dataset data/vla/isaac/rendered/pick_block_sim_light500.hdf5
"""

import argparse
import math
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('source', help='HDF5 of recorded episodes (make vla-sim-collect-manual)')
parser.add_argument('--dataset', required=True, help='HDF5 file to write the episodes with images into')
parser.add_argument('--success_steps', type=int, default=15, help='steps the block has to stay lifted at the end')
add_launcher_args(parser)
args = parser.parse_args()
args.enable_cameras = True

import gymnasium as gym  # noqa: E402
import h5py  # noqa: E402
import torch  # noqa: E402
from isaaclab.envs.utils._manual_success import _prepare_success_term  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import diegobot_tasks  # noqa: E402
from pick_block_env import record_successes, save_success  # noqa: E402
from pick_block_mimic import PickBlockMimicVisualEnvCfg  # noqa: E402


def episodes():
    with h5py.File(args.source, 'r') as f:
        for name in sorted(f['data'], key=lambda n: int(n.split('_')[-1])):
            group = f['data'][name]
            block = group['obs/block'][0]
            qx, qy, qz, qw = block[3:7]
            yaw = 2 * math.atan2(qz, qw)
            yield name, group['obs/joint_pos'][0], (float(block[0]), float(block[1]), yaw), group['actions'][:]


def main():
    env_cfg = PickBlockMimicVisualEnvCfg()
    env_cfg.scene.num_envs = 1
    env_cfg.sim.device = args.device
    env_cfg.env_name = diegobot_tasks.MIMIC_VISUAL_TASK_ID
    success_term = _prepare_success_term(env_cfg)
    env_cfg.terminations.time_out = None
    record_successes(env_cfg, args.dataset)

    diegobot_tasks.register()
    with launch_simulation(env_cfg, args):
        env = gym.make(diegobot_tasks.MIMIC_VISUAL_TASK_ID, cfg=env_cfg).unwrapped
        saved = tried = 0
        with torch.inference_mode():
            for name, joints, block, actions in episodes():
                env.arm_start = torch.tensor(joints, dtype=torch.float32, device=env.device)
                env.block_start = block
                env.recorder_manager.reset()
                env.reset()
                lifted = 0
                for action in actions:
                    env.step(torch.tensor(action, dtype=torch.float32, device=env.device).unsqueeze(0))
                    lifted = lifted + 1 if bool(success_term.func(env, **success_term.params)[0]) else 0
                tried += 1
                ok = lifted >= args.success_steps
                if ok:
                    save_success(env)
                    saved += 1
                print(f'{name}: {"saved" if ok else "not lifted at the end, skipped"}', flush=True)
        print(f'saved {saved} of {tried} episodes into {args.dataset}', flush=True)
        env.close()


if __name__ == '__main__':
    main()
