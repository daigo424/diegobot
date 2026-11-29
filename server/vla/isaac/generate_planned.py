"""Record block picks done by the real robot's planned top-down grasp, with the head and wrist images.

The motion mirrors amr_manipulation's manipulator: open the gripper, move above the block (a smooth joint-space move
here, MoveIt on the robot), go straight down at the same speed, close, lift straight up. The grasp uses the robot's
own top-down IK and wrist-roll rule, so the same motions can later be recorded on the real robot. Episodes start at
the policy's home pose and are saved only when the block ends up lifted. Run with the Isaac Lab Python environment, e.g.
    DIEGOBOT_LIGHT=600 python server/vla/isaac/generate_planned.py --dataset data/vla/isaac/demos/pick_block_planned.hdf5 \
        --num_demos 50 --num_envs 4
"""

import argparse
import math
import os
import sys
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

REPO = Path(__file__).resolve().parents[3]
parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--dataset', required=True, help='HDF5 file to write the successful episodes into')
parser.add_argument('--num_demos', type=int, default=10)
parser.add_argument('--num_envs', type=int, default=4)
parser.add_argument('--seed', type=int, default=1)
parser.add_argument('--no_images', action='store_true', help='skip the cameras (to check the motions quickly)')
add_launcher_args(parser)
args = parser.parse_args()
args.enable_cameras = not args.no_images

import gymnasium as gym  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
import yaml  # noqa: E402
from isaaclab.envs.utils._manual_success import _prepare_success_term  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, str(REPO / 'edge/workspace/src/amr_manipulation'))
import diegobot_tasks  # noqa: E402
from amr_manipulation.top_down_ik import TopDownIK  # noqa: E402
from diegobot_scene import ARM_JOINTS, BLOCK_SIZE, HOME_JOINTS  # noqa: E402
from pick_block_env import record_successes, save_success  # noqa: E402
from pick_block_mimic import PickBlockMimicEnvCfg, PickBlockMimicVisualEnvCfg  # noqa: E402

URDF = REPO / '.claude/report/isaac-scene-inputs/robot.urdf'
MANIPULATOR = REPO / 'edge/workspace/src/amr_manipulation/config/manipulator.yaml'
# Range the block centre is drawn from (base_footprint and base_link share x and y); poses the grasp cannot
# reach are drawn again.
BLOCK_X, BLOCK_Y = (0.10, 0.22), (0.04, 0.16)
# Joint speed of the move above the block; MoveIt plans it on the robot.
MOVE_SPEED = 1.0


def manipulator_params():
    params = yaml.safe_load(MANIPULATOR.read_text())
    return next(v['ros__parameters'] for v in params.values() if 'tcp_offset' in v.get('ros__parameters', {}))


class Planner:
    def __init__(self, params, step_dt, rng):
        self.p, self.dt, self.rng = params, step_dt, rng
        # Positions are in base_link, as on the robot; the floor is at floor_z there.
        self.ik = TopDownIK(URDF.read_text(), 'base_link', params.get('tip_link', 'gripper_frame_link'),
                            'wrist_roll', tcp_offset=params['tcp_offset'])
        self.home = dict(zip(ARM_JOINTS, HOME_JOINTS))

    def roll_across(self, q, yaw):
        """The manipulator's rule: turn the wrist so the jaws close across the block's short side."""
        x = self.ik.fk(q)[:2, 0]
        delta = (yaw + np.pi / 2 - np.arctan2(x[1], x[0]) + np.pi / 2) % np.pi - np.pi / 2
        lo, hi = self.ik.lower['wrist_roll'], self.ik.upper['wrist_roll']
        base = self.p['grasp_roll']
        return next((r for r in (base + delta, base + delta - np.pi, base + delta + np.pi) if lo + 0.02 <= r <= hi - 0.02),
                    base)

    def solve(self, xyz, roll, seed):
        return self.ik.solve(xyz, roll, [seed, self.home])

    def plan(self, block):
        """Joint targets (steps, 6) for one pick of the block at (x, y, yaw), or None when out of reach."""
        x, y, yaw = block
        grasp_z = max(BLOCK_SIZE[2] + self.p['floor_z'] - self.p['grasp_depth'], self.p['min_tool_z'])
        q = self.solve((x, y, grasp_z), self.p['grasp_roll'], self.home)
        if q is None:
            return None
        roll = self.roll_across(q, yaw)
        above = self.solve((x, y, grasp_z + self.p['pregrasp_height']), roll, q)
        if above is None:
            return None
        arm = lambda q_: np.array([q_[n] for n in ARM_JOINTS[:5]])  # noqa: E731
        opened, closed = self.p['gripper_open'], self.p['gripper_close']
        rows = []

        def hold(q_, gripper, seconds):
            rows.extend([np.append(arm(q_), gripper)] * max(1, round(seconds / self.dt)))

        def move(q0, q1, g0, g1):
            a0, a1 = arm(q0), arm(q1)
            n = max(2, round(max(np.abs(a1 - a0).max() / MOVE_SPEED, 1.0) / self.dt))
            for s in np.linspace(0.0, 1.0, n)[1:]:
                s = s * s * s * (10 - 15 * s + 6 * s * s)  # minimum-jerk profile
                rows.append(np.append(a0 + (a1 - a0) * s, g0 + (g1 - g0) * s))

        def straight(q0, z0, z1, gripper):
            n = max(2, round(abs(z1 - z0) / self.p['linear_speed'] / self.dt))
            q_ = q0
            for z in np.linspace(z0, z1, n)[1:]:
                q_ = self.solve((x, y, z), roll, q_) or q_
                rows.append(np.append(arm(q_), gripper))
            return q_

        hold(self.home, 0.0, 0.3)
        move(self.home, above, 0.0, opened)
        hold(above, opened, 0.2)
        down = straight(above, grasp_z + self.p['pregrasp_height'], grasp_z, opened)
        rows.extend([np.append(arm(down), opened + (closed - opened) * s) for s in np.linspace(0, 1, round(0.6 / self.dt))])
        hold(down, closed, 0.3)
        straight(down, grasp_z, grasp_z + self.p['lift_height'], closed)
        rows.extend([rows[-1]] * round(0.5 / self.dt))
        return np.array(rows, dtype=np.float32)

    def sample(self):
        """A block pose the grasp reaches, and its plan."""
        while True:
            block = (self.rng.uniform(*BLOCK_X), self.rng.uniform(*BLOCK_Y), self.rng.uniform(-np.pi / 2, np.pi / 2))
            plan = self.plan(block)
            if plan is not None:
                return block, plan


def main():
    env_cfg = PickBlockMimicEnvCfg() if args.no_images else PickBlockMimicVisualEnvCfg()
    env_cfg.scene.num_envs = args.num_envs
    env_cfg.sim.device = args.device
    env_cfg.env_name = diegobot_tasks.MIMIC_VISUAL_TASK_ID
    success_term = _prepare_success_term(env_cfg)
    env_cfg.terminations.time_out = None
    record_successes(env_cfg, args.dataset)
    rng = np.random.default_rng(args.seed)
    torch.manual_seed(args.seed)

    diegobot_tasks.register()
    with launch_simulation(env_cfg, args):
        env = gym.make(diegobot_tasks.MIMIC_VISUAL_TASK_ID, cfg=env_cfg).unwrapped
        planner = Planner(manipulator_params(), env.step_dt, rng)
        plans, steps = {}, np.zeros(env.num_envs, dtype=int)
        env.block_start = {}
        for i in range(env.num_envs):
            env.block_start[i], plans[i] = planner.sample()
        env.reset()
        saved = tried = 0
        with torch.inference_mode():
            while saved < args.num_demos and env.sim.is_running():
                action = torch.tensor(np.stack([plans[i][min(steps[i], len(plans[i]) - 1)]
                                                for i in range(env.num_envs)]), device=env.device)
                _, _, terminated, _, _ = env.step(action)
                steps += 1
                lifted = success_term.func(env, **success_term.params)
                for i in range(env.num_envs):
                    if terminated[i]:
                        # The block fell off and the env was reset with the same block: plan it again.
                        steps[i] = 0
                        continue
                    if steps[i] < len(plans[i]):
                        continue
                    tried += 1
                    if bool(lifted[i]):
                        save_success(env, i)
                        saved += 1
                    print(f'{saved}/{tried} saved (env {i}, block {np.round(env.block_start[i], 3).tolist()}, '
                          f'{"lifted" if lifted[i] else "failed"})', flush=True)
                    env.block_start[i], plans[i] = planner.sample()
                    steps[i] = 0
                    env.reset(env_ids=torch.tensor([i], device=env.device))
        print(f'saved {saved} of {tried} episodes into {args.dataset}', flush=True)
        env.close()


if __name__ == '__main__':
    main()
