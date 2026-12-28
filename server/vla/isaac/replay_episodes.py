"""実機のエピソードを積み木をつかむ課題で再生し、シミュレーターでも持ち上がったものを保存する。

各エピソードは、estimate_block_poses.pyが求めた位置に積み木を置き、アームを記録の最初の角度にして始める。
アームは記録したフォロワーの角度に従い、グリッパーはリーダーの角度に従う。フォロワーの角度は指が積み木に当たって
止まった所なので、そこを目標にしても、ほとんど挟む力が出ないため。保存したHDF5はIsaac Lab Mimicの元のデータになる。
Isaac LabのPython環境で動かす。例:
    python server/vla/isaac/replay_episodes.py data/vla/isaac/replay/pick_block_v2 \
        --dataset data/vla/isaac/demos/pick_block_v2_replay.hdf5
"""

import argparse
import json
import os
import sys
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('replay', type=Path, help='folder with episodes.json from estimate_block_poses.py')
parser.add_argument('--dataset', required=True, help='HDF5 file to write the episodes that succeed into')
parser.add_argument('--episodes', type=int, nargs='*', help='only these episodes (default: all)')
parser.add_argument('--success_steps', type=int, default=15, help='steps the block has to stay lifted')
parser.add_argument('--hold', type=float, default=1.0, help='seconds to keep the last pose after the recording ends')
add_launcher_args(parser)
args = parser.parse_args()
args.enable_cameras = False

import gymnasium as gym  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from isaaclab.envs.utils._manual_success import _prepare_success_term  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from pick_block_env import (  # noqa: E402
    TASK_ID, PickBlockEnvCfg, block_grasped, record_successes, save_success)


def resample(frames, fps, rate):
    """記録したコマを直線で補間し、制御の周期に合わせる。"""
    frames = np.asarray(frames)
    t = np.arange(len(frames)) / fps
    tq = np.arange(0.0, t[-1] + 1e-9, 1.0 / rate)
    return np.stack([np.interp(tq, t, frames[:, j]) for j in range(frames.shape[1])], axis=1)


def main():
    data = json.loads((args.replay / 'episodes.json').read_text())
    episodes = [e for e in data['episodes'] if 'block' in e and (not args.episodes or e['episode'] in args.episodes)]
    env_cfg = PickBlockEnvCfg().without_cameras()
    env_cfg.sim.device = args.device
    env_cfg.env_name = TASK_ID
    success_term = _prepare_success_term(env_cfg)
    env_cfg.terminations.time_out = None
    record_successes(env_cfg, args.dataset)

    with launch_simulation(env_cfg, args):
        env = gym.make(TASK_ID, cfg=env_cfg).unwrapped
        rate = 1.0 / env.step_dt
        results = []
        with torch.inference_mode():
            for entry in episodes:
                plan = resample(entry['joints'], data['fps'], rate)
                plan[:, 5] = resample(entry['leader'], data['fps'], rate)[:, 5]
                plan = np.concatenate([plan, np.repeat(plan[-1:], int(args.hold * rate), axis=0)])
                env.arm_start = torch.tensor(plan[0], dtype=torch.float32, device=env.device)
                env.block_start = entry['block']
                env.recorder_manager.reset()
                env.reset()
                lifted, grasped_at, saved, peak = 0, None, False, 0.0
                for i, target in enumerate(plan):
                    env.step(torch.tensor(target, dtype=torch.float32, device=env.device).unsqueeze(0))
                    if grasped_at is None and bool(block_grasped(env)[0]):
                        grasped_at = i
                    z = float(env.scene['block'].data.root_pos_w.torch[0, 2] - env.scene.env_origins[0, 2])
                    peak = max(peak, z)
                    lifted = lifted + 1 if bool(success_term.func(env, **success_term.params)[0]) else 0
                    if lifted >= args.success_steps:
                        save_success(env)
                        saved = True
                        break
                pos = env.scene['block'].data.root_pos_w.torch[0] - env.scene.env_origins[0]
                results.append((entry['episode'], saved))
                print(f"episode {entry['episode']:3d}: {'saved ' if saved else 'failed'}  grasp step {grasped_at}  "
                      f"block peak height {peak:.3f} m  block now ({pos[0]:.3f}, {pos[1]:.3f}, {pos[2]:.3f})",
                      flush=True)
        print(f'saved {sum(s for _, s in results)} of {len(results)} episodes into {args.dataset}', flush=True)
        env.close()


if __name__ == '__main__':
    main()
