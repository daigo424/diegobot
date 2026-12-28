"""実機と同じ、計算で決めた真上からのつかみ方で積み木をつかみ、頭部・手首カメラの画像と一緒に記録する。

動きはamr_manipulationのmanipulatorに合わせる: 指を開く→積み木の上へ動く(実機はMoveIt、ここでは関節をなめらかに動かす)
→同じ速さで真下へ下ろす→閉じる→真上へ持ち上げる。真下向きのIKと手首のひねりの決め方も実機のものを使うので、
同じ動きを後で実機でも記録できる。エピソードはポリシーの始めの姿勢から始め、積み木が持ち上がったものだけを保存する。
Isaac LabのPython環境で動かす。例:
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

URDF = Path(__file__).resolve().parent / 'robot.urdf'
MANIPULATOR = REPO / 'edge/workspace/src/amr_manipulation/config/manipulator.yaml'
# 積み木の中心を選ぶ範囲(base_footprintとbase_linkはx・yが同じ)。つかめない位置なら選び直す。
BLOCK_X, BLOCK_Y = (0.10, 0.22), (0.04, 0.16)
# 積み木の上へ動くときの関節の速さ。実機ではMoveItが計画する。
MOVE_SPEED = 1.0


def manipulator_params():
    params = yaml.safe_load(MANIPULATOR.read_text())
    return next(v['ros__parameters'] for v in params.values() if 'tcp_offset' in v.get('ros__parameters', {}))


class Planner:
    def __init__(self, params, step_dt, rng):
        self.p, self.dt, self.rng = params, step_dt, rng
        # 位置は実機と同じくbase_linkで表す。そこでの床の高さがfloor_z。
        self.ik = TopDownIK(URDF.read_text(), 'base_link', params.get('tip_link', 'gripper_frame_link'),
                            'wrist_roll', tcp_offset=params['tcp_offset'])
        self.home = dict(zip(ARM_JOINTS, HOME_JOINTS))

    def roll_across(self, q, yaw):
        """manipulatorと同じ決め方。指が積み木の短い辺を挟むように手首をひねる。"""
        x = self.ik.fk(q)[:2, 0]
        delta = (yaw + np.pi / 2 - np.arctan2(x[1], x[0]) + np.pi / 2) % np.pi - np.pi / 2
        lo, hi = self.ik.lower['wrist_roll'], self.ik.upper['wrist_roll']
        base = self.p['grasp_roll']
        return next((r for r in (base + delta, base + delta - np.pi, base + delta + np.pi) if lo + 0.02 <= r <= hi - 0.02),
                    base)

    def solve(self, xyz, roll, seed):
        return self.ik.solve(xyz, roll, [seed, self.home])

    def plan(self, block):
        """(x, y, yaw)の積み木を1回つかむ関節の目標の並び(ステップ数, 6)。届かなければNone。"""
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
                s = s * s * s * (10 - 15 * s + 6 * s * s)  # 加速度の変化が最も少ない、なめらかな進み方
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
        """つかめる積み木の位置と、そのつかみ方。"""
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
                        # 積み木が落ちて、同じ積み木の位置で環境がリセットされたので、最初からやり直す。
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
