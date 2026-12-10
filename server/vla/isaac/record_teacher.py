"""Run the PPO teacher on random block poses and save the episodes it lifts the block in, without images.

The output has the layout of make vla-sim-collect-manual's recordings (start arm angles and block pose, absolute joint
targets per step), so render_sources.py can replay it with the cameras and the varied look. Run with the Isaac Lab
Python environment, e.g.
    python server/vla/isaac/record_teacher.py logs/rsl_rl/diegobot_pick_block_teacher/<run>/model_2999.pt \
        --out data/vla/isaac/raw/pick_block_teacher.hdf5 --episodes 200
"""

import argparse
import datetime
import os
import sys

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('checkpoint', help='model_<iteration>.pt saved by make vla-rl-sim-train')
parser.add_argument('--out', required=True, help='HDF5 file to write the lifted episodes into')
parser.add_argument('--episodes', type=int, default=200, help='lifted episodes to save')
parser.add_argument('--num_envs', type=int, default=64)
parser.add_argument('--seed', type=int, default=0, help='seed for the block poses (use different ones for runs to be merged)')
parser.add_argument('--task', default='Pick up the block', help='instruction kept on the episodes')
parser.add_argument('--lift_height', type=float, default=None,
                    help='how far the held block has to be up [m] (default: the task\'s success height)')
parser.add_argument('--hold_steps', type=int, default=20, help='steps the block has to stay lifted before cutting')
parser.add_argument('--slow', type=float, default=1.0,
                    help='stretch the joint targets in time by this factor (the teacher moves faster than the real arm)')
add_launcher_args(parser)
args = parser.parse_args()

import gymnasium as gym  # noqa: E402
import h5py  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from isaaclab_rl.rsl_rl import (  # noqa: E402
    RslRlVecEnvWrapper, check_rsl_rl_version, create_rsl_rl_runner, handle_deprecated_rsl_rl_cfg)

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import diegobot_tasks  # noqa: E402
from pick_block_env import ARM_JOINTS, BLOCK_SIZE, LIFT_HEIGHT, block_pose, joint_ids  # noqa: E402
from pick_block_rl import PickBlockTeacherEnvCfg, PickBlockTeacherPPOCfg, LIFTED_CORNER, held, lowest_corner  # noqa: E402


def stretch(targets, factor):
    """Linearly resample the target rows to ``factor`` times as many steps."""
    if factor == 1.0:
        return targets
    n = len(targets)
    t = np.linspace(0, n - 1, max(2, round(n * factor)))
    return np.stack([np.interp(t, np.arange(n), targets[:, j]) for j in range(targets.shape[1])], axis=1)


def main():
    env_cfg = PickBlockTeacherEnvCfg()
    env_cfg.scene.num_envs = args.num_envs
    env_cfg.sim.device = args.device
    env_cfg.seed = args.seed
    agent_cfg = handle_deprecated_rsl_rl_cfg(PickBlockTeacherPPOCfg(), check_rsl_rl_version())

    diegobot_tasks.register()
    with launch_simulation(env_cfg, args):
        env = gym.make(diegobot_tasks.TEACHER_TASK_ID, cfg=env_cfg)
        base = env.unwrapped
        wrapped = RslRlVecEnvWrapper(env, clip_actions=agent_cfg.clip_actions)
        runner = create_rsl_rl_runner(wrapped, agent_cfg)
        runner.load(args.checkpoint)
        policy = runner.get_inference_policy(device=base.device)
        robot = base.scene['robot']
        arm = joint_ids(robot, ARM_JOINTS)
        horizon = int(base.max_episode_length)
        lift_height = LIFT_HEIGHT if args.lift_height is None else args.lift_height
        # The relative arm action can aim past the joint limits; the real arm's controller would refuse such targets.
        limits = robot.data.joint_pos_limits.torch[0, arm].cpu().numpy()

        os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
        saved = tried = lifted_total = 0
        with h5py.File(args.out, 'w') as f, torch.inference_mode():
            data = f.create_group('data')
            data.attrs['env_args'] = '{}'
            while saved < args.episodes:
                obs, _ = wrapped.reset()
                start_joints = robot.data.joint_pos.torch[:, arm].cpu().numpy()
                start_block = block_pose(base).cpu().numpy()
                targets, lifted, alive = [], torch.zeros(base.num_envs, dtype=torch.int32, device=base.device), \
                    torch.ones(base.num_envs, dtype=torch.bool, device=base.device)
                done_at = torch.full((base.num_envs,), -1, dtype=torch.int64, device=base.device)
                for t in range(horizon - 1):
                    obs, _, dones, _ = wrapped.step(policy(obs))
                    targets.append(np.clip(robot.data.joint_pos_target.torch[:, arm].cpu().numpy(), limits[:, 0], limits[:, 1]))
                    alive &= ~dones.bool() | (done_at >= 0)
                    up = base.scene['block'].data.root_pos_w.torch[:, 2] - base.scene.env_origins[:, 2] - BLOCK_SIZE[2] / 2
                    lifted = torch.where((up > lift_height) & (lowest_corner(base) > LIFTED_CORNER) & held(base), lifted + 1, torch.zeros_like(lifted))
                    newly = (lifted >= args.hold_steps) & (done_at < 0) & alive
                    done_at[newly] = t + 1
                targets = np.stack(targets, axis=1)
                tried += base.num_envs
                lifted_total = lifted_total + int((done_at >= 0).sum())
                for i in (done_at >= 0).nonzero().flatten().tolist():
                    if saved >= args.episodes:
                        break
                    actions = stretch(targets[i, :done_at[i]], args.slow)
                    g = data.create_group(f'demo_{saved}')
                    g.create_dataset('actions', data=actions.astype(np.float32))
                    g.create_dataset('obs/joint_pos', data=start_joints[i][None].astype(np.float32))
                    g.create_dataset('obs/block', data=start_block[i][None].astype(np.float32))
                    g.attrs.update(num_samples=len(actions), success=True, task=args.task, scene='',
                                   recorded_at=datetime.datetime.now().astimezone().isoformat(timespec='seconds'))
                    saved += 1
                print(f'lifted {lifted_total} of {tried} tried, saved {saved}', flush=True)
            data.attrs['total'] = sum(len(g['actions']) for g in data.values())
        print(f'saved {saved} of {tried} episodes into {args.out}', flush=True)
        env.close()


if __name__ == '__main__':
    main()
