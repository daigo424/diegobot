"""Convert episodes generated in Isaac Lab (with the head and wrist images) into a LeRobot dataset shaped like the
real recordings, so both can be trained on together.

Run with the LeRobot Python environment, e.g.
    python server/vla/isaac/hdf5_to_lerobot.py data/vla/isaac/demos/pick_block_mimic.hdf5 \
        data/vla/lerobot/pick_block_sim_mimic [--task "Pick up the block"]
"""
import argparse
import shutil
from pathlib import Path

import h5py
import numpy as np
from lerobot.datasets.lerobot_dataset import LeRobotDataset

JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
CAMERAS = {'head': 'obs/head_rgb', 'wrist': 'obs/wrist_rgb'}
SIM_FPS = 30


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('hdf5', type=Path, nargs='+', help='Isaac Lab datasets (successful episodes only)')
    parser.add_argument('out', type=Path)
    parser.add_argument('--task', help='instruction for episodes that do not keep one (make vla-sim-collect-manual and vla-sim-collect-mimic keep it)')
    parser.add_argument('--force-task', help='instruction for every episode, replacing the kept one')
    parser.add_argument('--repo-id')
    parser.add_argument('--fps', type=int, default=15, help='frame rate of the real recordings')
    parser.add_argument('--overwrite', action='store_true')
    args = parser.parse_args()
    if SIM_FPS % args.fps:
        raise SystemExit(f'--fps has to divide {SIM_FPS}')
    if args.out.exists():
        if not args.overwrite:
            raise SystemExit(f'{args.out} exists (--overwrite to replace it)')
        shutil.rmtree(args.out)

    files = [h5py.File(p, 'r') for p in args.hdf5]
    first = next(iter(files[0]['data'].values()))
    features = {
        'observation.state': {'dtype': 'float32', 'shape': (len(JOINTS),), 'names': JOINTS},
        'action': {'dtype': 'float32', 'shape': (len(JOINTS),), 'names': JOINTS},
    }
    for name, key in CAMERAS.items():
        features[f'observation.images.{name}'] = {'dtype': 'video', 'shape': first[key].shape[1:],
                                                  'names': ['height', 'width', 'channels']}
    dataset = LeRobotDataset.create(args.repo_id or f'diegobot/{args.out.name}', args.fps, features, root=args.out,
                                    robot_type='diegobot_so101', use_videos=True)
    step = SIM_FPS // args.fps
    total = 0
    for path, f in zip(args.hdf5, files):
        for name in sorted(f['data'], key=lambda n: int(n.split('_')[-1])):
            episode = f['data'][name]
            if not episode.attrs.get('success', True):
                continue
            task = args.force_task or episode.attrs.get('task', f['data'].attrs.get('task', args.task))
            if task is None:
                raise SystemExit(f'{path} {name} keeps no instruction; give --task')
            state = episode['obs/joint_pos'][::step].astype(np.float32)
            action = episode['actions'][::step].astype(np.float32)
            images = {cam: episode[key][::step] for cam, key in CAMERAS.items()}
            for k in range(len(state)):
                frame = {'observation.state': state[k], 'action': action[k], 'task': str(task)}
                for cam in CAMERAS:
                    frame[f'observation.images.{cam}'] = images[cam][k]
                dataset.add_frame(frame)
            dataset.save_episode()
            total += 1
            print(f'{path.name} {name}: {len(state)} frames ({len(state) / args.fps:.1f} s)', flush=True)
    dataset.finalize()
    print(f'saved {total} episodes: {args.out}')


if __name__ == '__main__':
    main()
