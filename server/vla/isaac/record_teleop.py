"""Drive the simulated arm with the SO-101 leader arm and record picks as Isaac Lab HDF5 files (Mimic's source demos).

The keys follow the real recorder (amr_teleop record_episodes): Enter starts an episode (the simulated arm jumps to the
leader's pose and the block is placed anew) and stops and saves it, f saves it as failed, x discards it or deletes the
last saved one, n <memo> sets the scene memo, q quits. Stopping with Enter saves a success only when the block is held
lifted; otherwise the episode goes to the failed file. The leader is read straight from its servo bus with the same
calibration as the real teleop, so no ROS is needed. Run with the Isaac Lab Python environment and a viewer, e.g.
    python server/vla/isaac/record_teleop.py --viz kit --dataset_dir data/vla/isaac/raw/pick_block --task "Pick up the block"
"""

import argparse
import json
import math
import os
import select
import sys
import time
from datetime import datetime
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

REPO = Path(__file__).resolve().parents[3]
TELEOP_PKG = REPO / 'edge/workspace/src/amr_teleop'

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('--dataset_dir', type=Path, required=True,
                    help='folder of the dataset; each run writes <start time>.hdf5 and <start time>_failed.hdf5 there')
parser.add_argument('--task', required=True, help='instruction the episodes are trained with')
parser.add_argument('--scene', default='', help='memo of the scene, kept on each episode')
parser.add_argument('--port', default='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5B79033560-if00',
                    help="leader arm's servo bus")
parser.add_argument('--success_steps', type=int, default=15, help='steps the block has to stay lifted to count as held')
parser.add_argument('--max_velocity', type=float, default=3.0, help='joint target speed limit [rad/s], as on the robot')
parser.add_argument('--viewer_cameras', type=Path, default=REPO / 'data/vla/isaac/viewer_cameras.json',
                    help='saved viewpoints of the window; the last one is restored at the start')
parser.add_argument('--cameras', action='store_true', help='also render the head and wrist cameras (slower)')
add_launcher_args(parser)
args = parser.parse_args()
args.enable_cameras = args.cameras
# Isaac Lab's recorder truncates an existing file when it opens it, so each run gets its own file named by its start.
args.dataset = str(args.dataset_dir / f'{datetime.now():%Y%m%d-%H%M%S}.hdf5')

import gymnasium as gym  # noqa: E402
import h5py  # noqa: E402
import isaaclab.sim as sim_utils  # noqa: E402
import torch  # noqa: E402
import yaml  # noqa: E402
from isaaclab.envs.utils._manual_success import _prepare_success_term  # noqa: E402
from isaaclab.markers import VisualizationMarkers, VisualizationMarkersCfg  # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, str(TELEOP_PKG))
from amr_teleop.feetech_bus import FeetechBus  # noqa: E402
from pick_block_env import TASK_ID, PickBlockEnvCfg, joint_ids, record_successes, save_episode  # noqa: E402

STEP_RAD = 2 * math.pi / 4096


class Leader:
    def __init__(self, port):
        cfg = yaml.safe_load((TELEOP_PKG / 'config/leader_teleop.yaml').read_text())['leader_teleop']['ros__parameters']
        self.ids, self.zero_raw, self.zero_angle = cfg['servo_ids'], cfg['zero_raw'], cfg['zero_angle']
        self.bus = FeetechBus(port)
        self.previous = None

    def read(self):
        """Joint angles [rad] in URDF terms, or None when the servos did not all answer."""
        raw = self.bus.read_positions(self.ids)
        if raw is None:
            return None
        q = [(r - z) * STEP_RAD + a for r, z, a in zip(raw, self.zero_raw, self.zero_angle)]
        # A servo reports one turn as 0-4095, so crossing the seam jumps a full turn; keep the angle continuous.
        previous = self.previous or [0.0] * len(q)
        q = [p + math.remainder(x - p, 2 * math.pi) for x, p in zip(q, previous)]
        self.previous = q
        return q

    def wait(self):
        while (q := self.read()) is None:
            print('waiting for the leader arm', flush=True)
            time.sleep(0.5)
        return q


HELP = ('Enter: 記録を始める/止めて保存(持ち上げていなければ失敗として保存)  f: 記録中なら止めて失敗として保存\n'
        'x: 記録中なら捨てる・止めた後なら直前の1本を消す  l: 成功した本の一覧  d <番号>: その本を消す\n'
        'n <メモ>: 次からの場面のメモ  q: 終わる\n'
        'save-camera <名前> / load-camera <名前> / list-camera / remove-camera <名前>: 画面の視点の保存・読み込み・一覧・削除\n'
        '(終わる時の視点は「前回」として保存し、次の起動で戻す)\n'
        '(文字の後にEnter)')
LAST_VIEW = '前回'


class Episodes:
    """This dataset's saved episodes over all its runs, in recording order, numbered from 1 for listing and deleting."""

    def __init__(self, files):
        # The current run's files stay open in the recorder; the earlier runs are read from disk.
        self.files = files
        self.current = {True: Path(args.dataset), False: Path(args.dataset).with_name(f'{Path(args.dataset).stem}_failed.hdf5')}

    def rows(self, success):
        rows = []
        for path in sorted(args.dataset_dir.glob('*.hdf5')):
            if path.stem.endswith('_failed') == success:
                continue
            if path == self.current[success]:
                group = self.files[success]._hdf5_data_group
                names = sorted(group, key=lambda n: int(n.split('_')[-1]))
                rows += [(path, n, dict(group[n].attrs)) for n in names]
                continue
            try:
                with h5py.File(path, 'r') as f:
                    group = f['data']
                    names = sorted(group, key=lambda n: int(n.split('_')[-1]))
                    rows += [(path, n, dict(group[n].attrs)) for n in names]
            except OSError:
                # Another run still writing it, or one that was killed before writing anything.
                continue
        return rows

    def delete(self, path, name):
        if path in self.current.values():
            handler = self.files[path == self.current[True]]
            del handler._hdf5_data_group[name]
            handler.flush()
        else:
            with h5py.File(path, 'a') as f:
                del f['data'][name]


def floor_marker():
    """A dot on the floor straight below the gripper and a line down to it, for the depth the viewer does not show."""
    red = sim_utils.PreviewSurfaceCfg(diffuse_color=(1.0, 0.1, 0.1), emissive_color=(0.6, 0.0, 0.0))
    return VisualizationMarkers(VisualizationMarkersCfg(prim_path='/Visuals/gripper_below', markers={
        'dot': sim_utils.CylinderCfg(radius=0.008, height=0.001, visual_material=red),
        'line': sim_utils.CylinderCfg(radius=0.0015, height=1.0, visual_material=red),
    }))


class ViewerCameras:
    """Named viewpoints of the window, kept in a JSON file as eye and target points."""

    def __init__(self, sim, path):
        self.sim, self.path = sim, path
        self.views = json.loads(path.read_text()) if path.exists() else {}

    def current(self):
        from omni.kit.viewport.utility.camera_state import ViewportCameraState
        state = ViewportCameraState()
        eye = state.position_world() if callable(state.position_world) else state.position_world
        target = state.target_world() if callable(state.target_world) else state.target_world
        return {'eye': [round(v, 4) for v in eye], 'target': [round(v, 4) for v in target]}

    def save(self, name):
        self.views[name] = self.current()
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self.views, ensure_ascii=False, indent=1))

    def remove(self, name):
        if self.views.pop(name, None) is None:
            return False
        self.path.write_text(json.dumps(self.views, ensure_ascii=False, indent=1))
        return True

    def load(self, name):
        view = self.views.get(name)
        if view:
            self.sim.set_camera_view(view['eye'], view['target'])
        return view is not None


def typed_command():
    if not select.select([sys.stdin], [], [], 0)[0]:
        return None
    return sys.stdin.readline().rstrip('\n')


def main():
    env_cfg = PickBlockEnvCfg()
    if not args.cameras:
        env_cfg.without_cameras()
    env_cfg.sim.device = args.device
    env_cfg.env_name = TASK_ID
    # The recorder decides success itself; the success term would otherwise reset the episode on its first step.
    success_term = _prepare_success_term(env_cfg)
    env_cfg.terminations.time_out = None
    record_successes(env_cfg, args.dataset, keep_failed=True)

    leader = Leader(args.port)
    with launch_simulation(env_cfg, args):
        env = gym.make(TASK_ID, cfg=env_cfg).unwrapped
        robot = env.scene['robot']
        ids = joint_ids(robot, env_cfg.actions.arm_action.joint_names + env_cfg.actions.gripper_action.joint_names)
        limits = robot.data.soft_joint_pos_limits.torch[0, ids]
        step_dt = env.step_dt
        max_step = args.max_velocity * step_dt
        files = {True: env.recorder_manager._dataset_file_handler,
                 False: env.recorder_manager._failed_episode_dataset_file_handler}

        def start_episode():
            env.arm_start = torch.tensor(leader.wait(), device=env.device).clamp(limits[:, 0], limits[:, 1])
            env.recorder_manager.reset()
            env.reset()
            return env.arm_start.clone()

        def stop(success, started_at):
            save_episode(env, success)
            handler = files[success]
            name = f'demo_{handler.demo_count - 1}'
            group = handler._hdf5_data_group[name]
            group.attrs.update(recorded_at=started_at, task=args.task, scene=scene)
            handler.flush()
            counts[success] += 1
            print(f'{"成功" if success else "失敗"}として保存した({name})', flush=True)
            return success, name

        scene = args.scene
        counts = {True: 0, False: 0}
        episodes = Episodes(files)
        marker = floor_marker()
        viewer = ViewerCameras(env.sim, args.viewer_cameras) if getattr(args, 'visualizer', None) else None
        if viewer:
            viewer.load(LAST_VIEW)

        def status():
            saved = len(episodes.rows(True))
            print(f'このDATASETの保存済み: 成功{saved}本・失敗{len(episodes.rows(False))}本'
                  f'(今回 成功{counts[True]}本・失敗{counts[False]}本)。'
                  + ('記録中' if recording else f'次は{saved + 1}本目') + f'\n{HELP}', flush=True)

        recording, last_saved, started_at = False, None, None
        lifted = 0
        # Follow the leader from the start, as the real teleop does, so the arm can be brought over before recording.
        target = start_episode()
        print(f'保存先 {args.dataset}\n指示文「{args.task}」 場面のメモ「{scene or "なし"}」', flush=True)
        status()
        next_time = time.monotonic()
        with torch.inference_mode():
            while env.sim.is_running():
                line = typed_command()
                key = None if line is None else line.strip().lower()
                if key == 'q':
                    break
                acted = key is not None
                words = line.split() if line else []
                if words and words[0].lower() in ('save-camera', 'load-camera', 'list-camera', 'remove-camera'):
                    command, name = words[0].lower(), ' '.join(words[1:])
                    if viewer is None:
                        print('画面を出していないので視点は使えない', flush=True)
                    elif command == 'list-camera':
                        print('保存した視点: ' + ('、'.join(viewer.views) or 'なし'), flush=True)
                    elif not name:
                        print(f'使い方: {command} <名前>', flush=True)
                    elif command == 'save-camera':
                        viewer.save(name)
                        print(f'視点「{name}」を保存した', flush=True)
                    elif command == 'remove-camera':
                        print(f'視点「{name}」を消した' if viewer.remove(name) else f'視点「{name}」は無い(list-cameraで一覧)',
                              flush=True)
                    elif viewer.load(name):
                        print(f'視点「{name}」にした', flush=True)
                    else:
                        print(f'視点「{name}」は無い(list-cameraで一覧)', flush=True)
                elif key is not None and (key == 'n' or key.startswith('n ')):
                    scene = line.strip()[1:].strip()
                    print(f'場面のメモ: 「{scene}」', flush=True)
                elif key == 'l' and not recording:
                    for n, (path, name, attrs) in enumerate(episodes.rows(True), 1):
                        print(f'  {n:3d}: {attrs.get("recorded_at", "?")[:19].replace("T", " ")}  '
                              f'{int(attrs.get("num_samples", 0)) * step_dt:5.1f}秒  {attrs.get("scene", "")}', flush=True)
                elif key is not None and key.startswith('d') and not recording:
                    rows = episodes.rows(True)
                    try:
                        path, name, _ = rows[int(key[1:]) - 1]
                        if int(key[1:]) < 1:
                            raise IndexError
                    except (ValueError, IndexError):
                        print(f'使い方: d <番号>(1〜{len(rows)}、lで一覧)', flush=True)
                    else:
                        print(f'{key[1:].strip()}本目を消す? 消すなら y+Enter', flush=True)
                        if sys.stdin.readline().strip().lower() == 'y':
                            episodes.delete(path, name)
                            if last_saved == (True, name) and path == episodes.current[True]:
                                last_saved = None
                            if path == episodes.current[True]:
                                counts[True] -= 1
                            print('消した', flush=True)
                        else:
                            print('消さなかった', flush=True)
                elif key == 'x':
                    if recording:
                        recording = False
                        print('捨てた', flush=True)
                    elif last_saved:
                        episodes.delete(episodes.current[last_saved[0]], last_saved[1])
                        counts[last_saved[0]] -= 1
                        print(f'消した: {last_saved[1]}', flush=True)
                        last_saved = None
                elif key == 'f' and recording:
                    last_saved, recording = stop(False, started_at), False
                elif key == '' and recording:
                    held = lifted >= args.success_steps
                    if not held:
                        print('積み木を持ち上げていないので、失敗として保存する', flush=True)
                    last_saved, recording = stop(held, started_at), False
                elif key == '' and not recording:
                    target, lifted, recording = start_episode(), 0, True
                    started_at = datetime.now().astimezone().isoformat(timespec='seconds')
                    next_time = time.monotonic()
                    print(f'記録を始めた({len(episodes.rows(True)) + 1}本目)', flush=True)
                q = leader.read()
                if q is not None:
                    goal = torch.tensor(q, device=env.device).clamp(limits[:, 0], limits[:, 1])
                    target = target + (goal - target).clamp(-max_step, max_step)
                _, _, terminated, _, _ = env.step(target.unsqueeze(0))
                if recording and bool(terminated[0]):
                    recording, acted = False, True
                    print('積み木が落ちてやり直しになったので捨てた', flush=True)
                elif recording:
                    lifted = lifted + 1 if bool(success_term.func(env, **success_term.params)[0]) else 0
                if acted:
                    status()
                tip = env.scene['ee_frame'].data.target_pos_w.torch[0, 0]
                floor = tip.clone()
                floor[2] = 0.0005
                middle = tip.clone()
                middle[2] = tip[2] / 2
                marker.visualize(translations=torch.stack([floor, middle]),
                                 scales=torch.tensor([[1.0, 1.0, 1.0], [1.0, 1.0, max(float(tip[2]), 1e-3)]]),
                                 marker_indices=[0, 1])
                next_time += step_dt
                time.sleep(max(0.0, next_time - time.monotonic()))
                next_time = max(next_time, time.monotonic() - step_dt)
        if viewer:
            viewer.save(LAST_VIEW)
        print(f'成功{counts[True]}本・失敗{counts[False]}本を保存した: {args.dataset}', flush=True)
        env.close()
    leader.bus.close()


if __name__ == '__main__':
    main()
