"""Run a trained policy closed-loop in the simulator and count the picks, through the same policy server the robot uses.

Start the server first (LeRobot environment): python server/vla/policy_server.py <checkpoint>/pretrained_model
then run this with the Isaac Lab environment, e.g.
    python server/vla/isaac/evaluate_policy.py --out data/vla/isaac/eval/smolvla_pick_block_v2 [--random 20] [--video]
Like policy_runner on the robot, it sends the head and wrist images as JPEG and the six joint angles at 15 Hz and
follows each returned action, limited to the joint ranges and a maximum joint speed.
"""

import argparse
import io
import json
import math
import os
import socket
import struct
import sys
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--out', type=Path, required=True, help='folder for the results (and videos)')
parser.add_argument('--host', default='127.0.0.1')
parser.add_argument('--port', type=int, default=5555)
parser.add_argument('--task', default='Pick up the block')
parser.add_argument('--random', type=int, default=0,
                    help='this many random block poses instead of the 3 x 3 grid with the block straight and sideways')
parser.add_argument('--seed', type=int, default=7)
parser.add_argument('--look', choices=['real', 'random'], default='real',
                    help='real: the floor and block of the real recordings; random: varied like the generated data')
parser.add_argument('--max_seconds', type=float, default=30.0)
parser.add_argument('--max_velocity', type=float, default=2.0, help='joint speed limit [rad/s], as policy_runner')
parser.add_argument('--save_video', action='store_true', help='save each trial as mp4')
add_launcher_args(parser)
args = parser.parse_args()
args.enable_cameras = True
# make vla-sim-eval runs this from the Isaac Lab folder; read a relative --out from the repository root instead.
if not args.out.is_absolute():
    args.out = Path(__file__).resolve().parents[3] / args.out

import gymnasium as gym  # noqa: E402
import numpy as np  # noqa: E402
import torch  # noqa: E402
from isaaclab.envs.utils._manual_success import _prepare_success_term  # noqa: E402
from PIL import Image  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import diegobot_tasks  # noqa: E402
from diegobot_scene import ARM_JOINTS  # noqa: E402
from pick_block_env import joint_ids  # noqa: E402
from pick_block_mimic import PickBlockMimicVisualEnvCfg  # noqa: E402

POLICY_FPS = 15
GRID_X, GRID_Y, GRID_YAW = (0.11, 0.155, 0.20), (0.03, 0.08, 0.13), (0.0, math.pi / 2)
SUCCESS_STEPS = 15


class PolicyClient:
    """The policy server's protocol: length-prefixed JSON header followed by the JPEG images."""

    def __init__(self, host, port):
        self.sock = socket.create_connection((host, port))
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def _send(self, header, images=None):
        images = images or {}
        header = dict(header, images={name: len(data) for name, data in images.items()})
        data = json.dumps(header).encode()
        self.sock.sendall(struct.pack('>I', len(data)) + data + b''.join(images.values()))
        size = struct.unpack('>I', self._recv(4))[0]
        return json.loads(self._recv(size))

    def _recv(self, n):
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError('policy server closed the connection')
            buf += chunk
        return bytes(buf)

    def reset(self):
        self._send({'reset': True})

    def act(self, state, images, task):
        return self._send({'reset': False, 'state': list(map(float, state)), 'task': task}, images)['action']


def jpeg(rgb):
    buf = io.BytesIO()
    Image.fromarray(rgb).save(buf, format='JPEG', quality=90)
    return buf.getvalue()


def trials():
    if args.random:
        rng = np.random.default_rng(args.seed)
        return [(rng.uniform(0.10, 0.22), rng.uniform(0.04, 0.16), rng.uniform(-math.pi / 2, math.pi / 2))
                for _ in range(args.random)]
    return [(x, y, yaw) for yaw in GRID_YAW for x in GRID_X for y in GRID_Y]


def main():
    env_cfg = PickBlockMimicVisualEnvCfg()
    env_cfg.scene.num_envs = 1
    env_cfg.sim.device = args.device
    if args.look == 'real':
        env_cfg.events.randomize_look = None
    success_term = _prepare_success_term(env_cfg)
    env_cfg.terminations.time_out = None
    env_cfg.terminations.block_dropping = None
    args.out.mkdir(parents=True, exist_ok=True)
    client = PolicyClient(args.host, args.port)

    diegobot_tasks.register()
    with launch_simulation(env_cfg, args):
        env = gym.make(diegobot_tasks.MIMIC_VISUAL_TASK_ID, cfg=env_cfg).unwrapped
        robot = env.scene['robot']
        ids = joint_ids(robot, ARM_JOINTS)
        limits = robot.data.soft_joint_pos_limits.torch[0, ids].cpu().numpy()
        repeat = round(1.0 / (POLICY_FPS * env.step_dt))
        max_step = args.max_velocity / POLICY_FPS
        results = []
        with torch.inference_mode():
            for n, block in enumerate(trials()):
                env.block_start = block
                obs, _ = env.reset()
                client.reset()
                target = robot.data.joint_pos.torch[0, ids].cpu().numpy()
                lifted, frames, success, ticks = 0, [], False, 0
                for ticks in range(1, int(args.max_seconds * POLICY_FPS) + 1):
                    head = obs['policy']['head_rgb'][0].cpu().numpy()
                    wrist = obs['policy']['wrist_rgb'][0].cpu().numpy()
                    state = obs['policy']['joint_pos'][0].cpu().numpy()
                    action = np.asarray(client.act(state, {'head': jpeg(head), 'wrist': jpeg(wrist)}, args.task))
                    goal = np.clip(action, limits[:, 0], limits[:, 1])
                    target = target + np.clip(goal - target, -max_step, max_step)
                    for _ in range(repeat):
                        obs, *_ = env.step(torch.tensor(target, dtype=torch.float32, device=env.device).unsqueeze(0))
                        lifted = lifted + 1 if bool(success_term.func(env, **success_term.params)[0]) else 0
                    if args.save_video:
                        frames.append(np.concatenate([head, np.asarray(Image.fromarray(wrist).resize((640, 480)))], 1))
                    if lifted >= SUCCESS_STEPS:
                        success = True
                        break
                results.append({'block': [round(v, 4) for v in block], 'success': success,
                                'seconds': round(ticks / POLICY_FPS, 1)})
                print(f'{n + 1}: block ({block[0]:.3f}, {block[1]:.3f}) yaw {math.degrees(block[2]):5.0f}deg '
                      f'{"lifted" if success else "failed"}', flush=True)
                if args.save_video and frames:
                    import imageio
                    imageio.mimwrite(args.out / f'trial_{n:02d}_{"ok" if success else "ng"}.mp4', frames,
                                     fps=POLICY_FPS, macro_block_size=8)
        rate = sum(r['success'] for r in results) / len(results)
        (args.out / 'results.json').write_text(json.dumps({'args': {k: str(v) for k, v in vars(args).items()},
                                                           'success_rate': rate, 'trials': results}, indent=1))
        print(f'success {sum(r["success"] for r in results)}/{len(results)} ({rate:.0%}) -> {args.out}', flush=True)
        env.close()


if __name__ == '__main__':
    main()
