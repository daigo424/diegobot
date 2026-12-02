"""学習したポリシーを、決めた場所・向きに積み木を置いては試すのを人の手なしで繰り返す。

積み木はMoveItのつかむ・置く動作で置き直し、ポリシーはpolicy_runnerと同じ動かし方で始める姿勢から動かす。
試している間の頭部・手首カメラの画像をコマごとにjpgで残す(動画にするのは開発機の側で行う)。
推論サーバーはポリシーごとに別のポートで先に起動しておく。
"""
import json
import sys
import math
import os
import threading
import time

import rclpy
from amr_interfaces.action import PickObject, PlaceObject
from control_msgs.action import GripperCommand
from geometry_msgs.msg import PointStamped
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage
from tf2_ros import Buffer, TransformListener

from amr_teleop.auto_collect import PICK_NAMES, PLACE_NAMES, AutoCollector, wait_future
from amr_teleop.policy_runner import PolicyClient, PolicyRunner
from amr_teleop.record_episodes import EpisodeRecorder


class AutoEval(AutoCollector):
    def __init__(self, recorder, runner):
        super().__init__(recorder)
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.runner = runner
        self.policy_names = p('policy_names', ['policy'])
        self.policy_ports = p('policy_ports', [5555])
        # x, y[m], 向き[度]を並べたもの。
        flat = p('positions', [0.126, 0.138, 66.0])
        self.positions = [flat[i:i + 3] for i in range(0, len(flat), 3)]
        self.output_dir = p('eval_dir', '/data/vla/eval/run')
        self.trials = p('trials', [0])  # 0なら全部。1始まりの番号で場所を絞る。
        # 持ち上げたとみなす、指先の床からの高さ。
        self.lift_height = p('lift_height', 0.04)
        # これより閉じていれば何も挟んでいない。
        self.empty_gripper = p('empty_gripper', -0.08)
        # これより開いていれば挟んでいない(幅3cmの積み木を挟むと約0.15)。
        self.full_gripper = p('full_gripper', 0.45)
        self.max_trial_attempts = p('max_trial_attempts', 3)
        self.max_pick_attempts = p('max_pick_attempts', 3)
        self.frame_dir = None
        self.frame_lock = threading.Lock()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        for name, topic in (('head', '/head_camera/color/image_raw/compressed'),
                            ('wrist', '/camera/camera/color/image_raw/compressed')):
            self.create_subscription(CompressedImage, topic, lambda m, n=name: self.on_frame(n, m),
                                     qos_profile_sensor_data)

    def on_frame(self, name, msg):
        with self.frame_lock:
            d = self.frame_dir
        if d is None:
            return
        with open(os.path.join(d, name, f'{time.time():.3f}.jpg'), 'wb') as f:
            f.write(bytes(msg.data))

    def start_frames(self, path):
        for n in ('head', 'wrist'):
            os.makedirs(os.path.join(path, n), exist_ok=True)
        with self.frame_lock:
            self.frame_dir = path

    def stop_frames(self):
        with self.frame_lock:
            self.frame_dir = None

    # 記録はしないので、つかむ動作の段階で記録を始めない。
    def on_pick_feedback(self, msg):
        self.stages.append([msg.feedback.stage, round(time.time(), 3)])

    def run_pick(self, target):
        goal = PickObject.Goal(queries=self.queries, color=self.color)
        if target is not None:
            goal.target_object = target
        self.stages = []
        if not self.pick.wait_for_server(timeout_sec=3.0):
            raise RuntimeError('/manipulator/pick がない(make manipulationを起動する)')
        handle = wait_future(self.pick.send_goal_async(goal, feedback_callback=self.on_pick_feedback), 10.0)
        if handle is None or not handle.accepted:
            raise RuntimeError('つかむ動作が受け付けられなかった')
        res = wait_future(handle.get_result_async(), 120.0)
        code = res.result.error_code if res else None
        return code, (res.result.message if res else 'no result')

    def place_at(self, x, y, yaw):
        goal = PlaceObject.Goal(use_yaw=True, yaw=yaw)
        goal.position = PointStamped()
        goal.position.header.frame_id = 'base_link'
        goal.position.point.x, goal.position.point.y, goal.position.point.z = x, y, self.floor_z
        handle = wait_future(self.place.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            raise RuntimeError('置く動作が受け付けられなかった')
        res = wait_future(handle.get_result_async(), 120.0)
        code = res.result.error_code if res else None
        if code == PlaceObject.Result.SUCCESS:
            self.placed = {'x': x, 'y': y, 'yaw': yaw, 'frame': 'base_link'}
            return True, ''
        return False, f'{PLACE_NAMES.get(code, "NO_RESULT")}: {res.result.message if res else ""}'

    def open_gripper(self):
        goal = GripperCommand.Goal()
        goal.command.position = float(self.gripper_open)
        if not self.grip.wait_for_server(timeout_sec=3.0):
            return False
        handle = wait_future(self.grip.send_goal_async(goal), 5.0)
        return handle is not None and handle.accepted and wait_future(handle.get_result_async(), 10.0) is not None

    def fingertip_height(self):
        try:
            t = self.tf_buffer.lookup_transform('base_link', 'gripper_frame_link', Time())
        except Exception:  # noqa: BLE001
            return None
        return t.transform.translation.z - self.floor_z

    def holding(self):
        return self.gripper_now is not None and self.empty_gripper < self.gripper_now < self.full_gripper

    def acquire(self):
        """積み木をMoveItでつかんで持ち上げた状態にする。"""
        for attempt in range(self.max_pick_attempts):
            target, reason = self.measure()
            if not self.go_home():
                raise RuntimeError('始める姿勢へ動かせない')
            if target is None:
                # 車体のすぐ前に押された積み木は頭部カメラから見えない。つかむ動作は目標が無ければ手首カメラで見下ろして探す。
                print(f'頭部カメラで測れない({reason})。手首カメラで探してつかむ', flush=True)
            code, message = self.run_pick(target)
            if code == PickObject.Result.OUT_OF_REACH and target is not None:
                # 車体の板の陰で頭部カメラの測った幅が実物より広くなることがある。手首カメラで測り直してつかむ。
                print(f'頭部カメラで測った形ではつかめない({message})。手首カメラで探してつかむ', flush=True)
                code, message = self.run_pick(None)
            if code == PickObject.Result.SUCCESS:
                return True
            print(f'MoveItでつかめなかった({PICK_NAMES.get(code, "NO_RESULT")}: {message})', flush=True)
            self.placed = None
        return False

    def run_policy(self, port):
        r = self.runner
        r.client = PolicyClient('127.0.0.1', port)
        r.start()
        time.sleep(0.5)
        if not r.running:
            return False
        while r.running:
            time.sleep(0.2)
        return True

    def restart_wrist_camera(self):
        """開発機の側でラズパイの手首カメラを起動し直してもらい、画像が届くまで待つ。"""
        request = os.path.join(self.output_dir, 'restart_wrist_camera')
        open(request, 'w').close()
        print('手首カメラが途切れた。起動し直してもらっている…', flush=True)
        deadline = time.time() + 180.0
        while time.time() < deadline:
            time.sleep(2.0)
            if os.path.exists(request):
                continue
            obs, missing = self.runner.observation()
            if obs is not None:
                time.sleep(3.0)
                return True
        return False

    def ensure_placed(self, x, y, yaw):
        if not self.holding() and not self.acquire():
            raise RuntimeError('積み木をMoveItでつかめないので止める(人が置き直す必要がある)')
        ok, message = self.place_at(x, y, yaw)
        if not ok and 'NOT_HOLDING' in message:
            if not self.acquire():
                raise RuntimeError('積み木をMoveItでつかめないので止める(人が置き直す必要がある)')
            ok, message = self.place_at(x, y, yaw)
        if not ok:
            # 持ったまま失敗すると次の場所でもつかみ直さずに置こうとするため、開いて落としておく。
            self.open_gripper()
        return ok, message

    def trial(self, name, port, index, x, y, yaw_deg):
        path = os.path.join(self.output_dir, name, f'pos{index}')
        for attempt in range(1, self.max_trial_attempts + 1):
            if os.path.exists(path):
                os.rename(path, f'{path}_aborted_{int(time.time())}')
            os.makedirs(path)
            print(f'--- {name} 場所{index} (x={x:.3f} y={y:.3f} 向き{yaw_deg:+.0f}°) {attempt}回目', flush=True)
            result = {'policy': name, 'position': index, 'x': x, 'y': y, 'yaw_deg': yaw_deg,
                      'attempt': attempt, 'started': time.time()}
            ok, message = self.ensure_placed(x, y, math.radians(yaw_deg))
            if not ok:
                result['error'] = f'置けなかった({message})'
                print(result['error'], flush=True)
                self.write_result(path, result)
                return
            if not self.go_home():
                raise RuntimeError('始める姿勢へ動かせない')
            self.start_frames(path)
            time.sleep(1.0)
            ran = self.run_policy(port)
            time.sleep(1.0)
            self.stop_frames()
            reason = self.runner.stop_reason
            height = self.fingertip_height()
            holding = self.holding()
            self.runner.restore()
            if reason is not None:
                result.update({'error': f'{reason} が途切れて止まった'})
                self.write_result(path, result)
                if not holding:
                    self.open_gripper()
                if reason != 'wrist camera' or not self.restart_wrist_camera():
                    raise RuntimeError(f'{reason} が途切れて戻らないので止める')
                continue
            success = bool(ran and holding and height is not None and height > self.lift_height)
            result.update({'ran': ran, 'gripper': self.gripper_now, 'fingertip_height': height,
                           'success_guess': success})
            print(f'結果(推定): {"○" if success else "×"}  グリッパー{self.gripper_now:+.2f} '
                  f'指先の高さ{(height or 0) * 100:.1f}cm', flush=True)
            self.write_result(path, result)
            if not holding:
                self.open_gripper()
            return
        print(f'{name} 場所{index}は{self.max_trial_attempts}回とも途中で止まった', flush=True)

    def write_result(self, path, result):
        result['finished'] = time.time()
        with open(os.path.join(path, 'result.json'), 'w') as f:
            json.dump(result, f, ensure_ascii=False, indent=1)

    def loop(self):
        wanted = [i for i in self.trials if i > 0]
        for name, port in zip(self.policy_names, self.policy_ports):
            for i, (x, y, yaw) in enumerate(self.positions, start=1):
                if wanted and i not in wanted:
                    continue
                if not rclpy.ok():
                    return
                self.trial(name, int(port), i, x, y, yaw)
        print('全部終わった', flush=True)


def main():
    rclpy.init()
    recorder = EpisodeRecorder(parameter_overrides=[Parameter('output_dir', value='/tmp/auto_eval_unused')])
    runner = PolicyRunner()
    node = AutoEval(recorder, runner)
    executor = MultiThreadedExecutor()
    for n in (recorder, runner, node):
        executor.add_node(n)
    threading.Thread(target=executor.spin, daemon=True).start()
    failed = False
    try:
        node.loop()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        print(e, flush=True)
        failed = True
    finally:
        node.stop_frames()
        runner.restore()
        for n in (node, runner, recorder):
            n.destroy_node()
        rclpy.try_shutdown()
    # 続けて別のポリシーを回す呼び出し側が、途中で止まったことを分かるようにする。
    sys.exit(1 if failed else 0)


if __name__ == '__main__':
    main()
