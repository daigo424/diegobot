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
from amr_interfaces.action import ApproachObject, PickObject, PlaceObject
from amr_manipulation.ros_util import execute
from builtin_interfaces.msg import Duration
from control_msgs.action import GripperCommand
from geometry_msgs.msg import PointStamped
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from amr_teleop.auto_collect import ARM_JOINTS, PICK_NAMES, PLACE_NAMES, AutoCollector, wait_future
from amr_teleop.policy_runner import PolicyClient, PolicyRunner

# policy_namesにこの名前を入れると、ポリシーの代わりにMoveItでつかむ(推論サーバーは要らない)。
MOVEIT_NAME = 'moveit'
from amr_teleop.record_episodes import EpisodeRecorder


class AutoEval(AutoCollector):
    def __init__(self, recorder, runner):
        super().__init__(recorder)
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.runner = runner
        self.policy_names = p('policy_names', ['policy'])
        self.policy_ports = p('policy_ports', [5555])
        # policy_namesと同じ順の、ポリシーごとの指示文を「|」で区切る。空の所はpolicy_runnerのtaskのまま。
        self.policy_tasks = p('policy_tasks', '').split('|')
        # 回の番号。0でなければeval_dirの下のr<番号>に分けて、全部の場所を番号の数だけ回す。
        self.rounds = p('rounds', [0])
        # x, y[m], 向き[度]を並べたもの。
        flat = p('positions', [0.126, 0.138, 66.0])
        self.positions = [flat[i:i + 3] for i in range(0, len(flat), 3)]
        self.output_dir = p('eval_dir', '/data/vla/eval/run')
        self.trials = p('trials', [0])  # 0なら全部。1始まりの番号で場所を絞る。
        # MoveItで始める姿勢へ戻せない時に、関節の軌道で直接戻す途中の、腕を持ち上げた姿勢(肩・肘・手首の曲げ)。
        self.raise_pose = p('raise_pose', [0.2, 0.6, 0.6])
        # この間なら積み木を挟んでいる(幅3cmの積み木で約+0.17、空で閉じると−0.15付近)。
        self.empty_gripper = p('empty_gripper', 0.08)
        self.full_gripper = p('full_gripper', 0.30)
        # ポリシーが長い辺(6cm)を挟んだまま止めると約+0.58で、空で半開きの時(約+0.69)と見分けられない。
        # この間ならグリッパーを閉じてから確かめる(挟んでいれば長い辺の幅で止まる)。
        self.unsure_gripper = p('unsure_gripper', [0.30, 1.2])
        self.long_gripper = p('long_gripper', 0.75)
        self.max_trial_attempts = p('max_trial_attempts', 3)
        self.max_pick_attempts = p('max_pick_attempts', 3)
        # 頭部カメラで測った物がこれより車体に近ければ、空振りした時も下がってからつかみ直す。
        self.near_x = p('near_x', 0.14)
        # ポリシーを動かす前に、置いた積み木がpolicy_near_xより近ければ下がる(車体のすぐ前は腕が届きにくく、お手本も少ない)。
        self.back_up_before_policy = p('back_up_before_policy', False)
        self.policy_near_x = p('policy_near_x', 0.12)
        # 測った物の中心がこれより遠ければ、下がらずに車体を近づける(下がるとさらに遠くなる)。
        self.far_reach = p('far_reach', 0.21)
        # 車体のふちに寄りかかって立った積み木は、もう少し下がると支えがなくなり床に倒れて寝る。
        self.topple_distance = p('topple_distance', 0.05)
        # 頭部カメラは赤をredと見分ける(手首カメラはorangeと見るためcolorを空にすることがある)。
        self.approach_color = p('approach_color', '') or self.color or self.queries[0].split()[0]
        self.approach_client = ActionClient(self, ApproachObject, '/behavior_server/approach')
        self.approached = False
        self.toppled = False
        self.frame_dir = None
        self.frame_lock = threading.Lock()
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
        return self.move_gripper(self.gripper_open)

    def move_gripper(self, position):
        goal = GripperCommand.Goal()
        goal.command.position = float(position)
        if not self.grip.wait_for_server(timeout_sec=3.0):
            return False
        handle = wait_future(self.grip.send_goal_async(goal), 5.0)
        return handle is not None and handle.accepted and wait_future(handle.get_result_async(), 10.0) is not None

    def holding_block(self):
        if self.gripper_now is None:
            return False
        if self.unsure_gripper[0] <= self.gripper_now <= self.unsure_gripper[1]:
            self.move_gripper(self.gripper_close)
            time.sleep(1.0)
            return self.empty_gripper < self.gripper_now < self.long_gripper
        return self.empty_gripper < self.gripper_now < self.full_gripper

    def wait_for_gripper(self, timeout=10.0):
        # 起動直後は関節角が届く前で、持っている積み木を持っていないと取り違え、つかむ動作が開いて落とす。
        deadline = time.time() + timeout
        while self.gripper_now is None:
            if time.time() > deadline:
                raise RuntimeError('/joint_states のグリッパーが届かない')
            time.sleep(0.1)

    def go_home(self):
        if super().go_home():
            return True
        # ポリシーが止めた姿勢がMoveItの当たりの形(実物より大きい)に引っかかると、計画を始められない。
        print('MoveItで始める姿勢へ動かせない。腕を持ち上げてから関節の軌道で直接戻す', flush=True)
        with self.runner.lock:
            now = self.runner.follower
        if now is None:
            return False
        raised = [now[0], min(now[1], self.raise_pose[0]), self.raise_pose[1], self.raise_pose[2], now[4]]
        trajectory = JointTrajectory(joint_names=ARM_JOINTS, points=[
            JointTrajectoryPoint(positions=[float(v) for v in raised], time_from_start=Duration(sec=3)),
            JointTrajectoryPoint(positions=[float(v) for v in self.home_pose[:5]], time_from_start=Duration(sec=7))])
        if execute(self.arm, trajectory, 10.0) != MoveItErrorCodes.SUCCESS:
            return False
        return super().go_home()

    def acquire(self):
        """積み木をMoveItでつかんで持ち上げた状態にする。"""
        for attempt in range(self.max_pick_attempts):
            target, reason = self.measure()
            if not self.go_home():
                raise RuntimeError('始める姿勢へ動かせない')
            if self.holding_block():
                # つかむ動作は最初にグリッパーを開くので、持ち上げた積み木をその場で落とす。
                print('積み木を持っているので、つかまずに置く', flush=True)
                return True
            if target is None:
                # 車体のすぐ前に押された積み木は頭部カメラから見えない。つかむ動作は目標が無ければ手首カメラで見下ろして探す。
                print(f'頭部カメラで測れない({reason})。手首カメラで探してつかむ', flush=True)
            code, message = self.run_pick(target)
            if code == PickObject.Result.OUT_OF_REACH and target is not None:
                # 車体の板の陰で頭部カメラの測った幅が実物より広くなることがある。手首カメラで測り直してつかむ。
                print(f'頭部カメラで測った形ではつかめない({message})。手首カメラで探してつかむ', flush=True)
                code, message = self.run_pick(None)
            if code == PickObject.Result.SUCCESS:
                self.return_forward()
                self.approached = self.toppled = False
                return True
            print(f'MoveItでつかめなかった({PICK_NAMES.get(code, "NO_RESULT")}: {message})', flush=True)
            self.placed = None
            # 車体のすぐ前の積み木は、手首カメラで探しても空振りしやすい。遠い物で空振りした時に下がると届かなくなる。
            near = target is None or target.obb_pose.pose.position.x < self.near_x
            if (code in (PickObject.Result.NOT_FOUND, PickObject.Result.OUT_OF_REACH)
                    or (code == PickObject.Result.GRASP_FAILED and near)):
                if self.is_far(target):
                    moved = self.approach_once()
                else:
                    moved = self.back_up_once() or self.topple_once()
                if moved and attempt == self.max_pick_attempts - 1:
                    # 最後の回の後に動いても、つかみ直す回が残らない。
                    return self.acquire_after_back_up()
        return False

    def is_far(self, target):
        """つかむ物(測れなければ頭部カメラで見えた一番確かな物)が、腕の届く所より遠いか。"""
        if target is None:
            seen = [o for o in self.recorder.found_objects if o.obb_valid and o.position.header.frame_id == 'base_link'
                    and o.color == self.approach_color]
            if not seen:
                return False
            target = max(seen, key=lambda o: o.score)
        c = target.obb_pose.pose.position
        return math.hypot(c.x, c.y) > self.far_reach

    def approach_once(self):
        """届かない所の積み木の前へ車体を動かす(1つの積み木につき1回)。"""
        if self.approached or not self.approach_client.wait_for_server(timeout_sec=1.0):
            return False
        self.approached = True
        self.show('approach')
        goal = ApproachObject.Goal(queries=self.queries, color=self.approach_color)
        handle = wait_future(self.approach_client.send_goal_async(goal), 10.0)
        if handle is None or not handle.accepted:
            return False
        res = wait_future(handle.get_result_async(), 120.0)
        ok = res is not None and res.result.error_code == ApproachObject.Result.SUCCESS
        print(f'車体を積み木へ近づけた({res.result.message})' if ok else
              f'車体を積み木へ近づけられなかった({res.result.message if res else "no result"})', flush=True)
        # 近づいた後の車体から見て戻る距離は分からないので、下がった分は戻らない。
        self.backed = 0.0
        self.placed = None
        return ok

    def topple_once(self):
        """下がった後もつかめない時に、もう少し下がって車体のふちに寄りかかった積み木を倒す。"""
        if self.toppled or self.backed < self.back_up_distance / 2:
            return False
        self.toppled = True
        return self.back_up(self.topple_distance) > 0.0

    def acquire_after_back_up(self):
        target, _ = self.measure()
        if not self.go_home():
            raise RuntimeError('始める姿勢へ動かせない')
        code, message = self.run_pick(target)
        if code == PickObject.Result.SUCCESS:
            self.return_forward()
            self.approached = self.toppled = False
            return True
        print(f'下がった後もMoveItでつかめなかった({PICK_NAMES.get(code, "NO_RESULT")}: {message})', flush=True)
        return False

    def run_moveit(self):
        """比べる元として、ポリシーの代わりに頭部カメラで測ってMoveItでつかむ(1回だけ、拾い直しはしない)。"""
        self.runner.stop_reason = None
        target, reason = self.measure()
        if not self.go_home():
            return False
        if target is None:
            print(f'頭部カメラで測れない({reason})。手首カメラで探してつかむ', flush=True)
        code, message = self.run_pick(target)
        print(f'MoveIt: {PICK_NAMES.get(code, "NO_RESULT")} {message}', flush=True)
        return True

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
        if self.holding_block():
            # ポリシーの前に下がってつかめた時は、拾い直しを通らないので、ここで戻らないと置く場所がずれる。
            self.return_forward()
        elif not self.acquire():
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
            result = {'policy': name, 'task': self.runner.task, 'position': index, 'x': x, 'y': y, 'yaw_deg': yaw_deg,
                      'attempt': attempt, 'started': time.time()}
            ok, message = self.ensure_placed(x, y, math.radians(yaw_deg))
            if not ok:
                result['error'] = f'置けなかった({message})'
                print(result['error'], flush=True)
                self.write_result(path, result)
                return
            if not self.go_home():
                raise RuntimeError('始める姿勢へ動かせない')
            if self.back_up_before_policy and x < self.policy_near_x and self.back_up_once():
                result['backed_up'] = self.backed
                if not self.go_home():
                    raise RuntimeError('始める姿勢へ動かせない')
            self.start_frames(path)
            time.sleep(1.0)
            if name == MOVEIT_NAME:
                ran = self.run_moveit()
            else:
                ran = self.run_policy(port)
            time.sleep(1.0)
            self.stop_frames()
            reason = self.runner.stop_reason
            height = self.runner.fingertip_height()
            # MoveItでつかんだ時はポリシーの指令が無いので、グリッパーの値で持っているかを見る。
            holding = self.holding_block() if name == MOVEIT_NAME else self.runner.holding()
            self.runner.restore()
            if reason is not None:
                result.update({'error': f'{reason} が途切れて止まった'})
                self.write_result(path, result)
                if not holding:
                    self.open_gripper()
                if reason != 'wrist camera' or not self.restart_wrist_camera():
                    raise RuntimeError(f'{reason} が途切れて戻らないので止める')
                continue
            success = bool(ran and holding and height is not None and height > self.runner.lift_height)
            result.update({'ran': ran, 'gripper': self.gripper_now, 'fingertip_height': height,
                           'success_guess': success, 'lifted_stop': self.runner.lifted_stop})
            print(f'結果(推定): {"○" if success else "×"}  グリッパー{self.gripper_now:+.2f} '
                  f'指先の高さ{(height or 0) * 100:.1f}cm', flush=True)
            self.write_result(path, result)
            if not holding:
                self.open_gripper()
            # 次の置き直しで頭部カメラから測れるよう、腕を視界の外の始める姿勢へ戻しておく。
            if not self.go_home():
                raise RuntimeError('始める姿勢へ動かせない')
            return
        print(f'{name} 場所{index}は{self.max_trial_attempts}回とも途中で止まった', flush=True)

    def write_result(self, path, result):
        result['finished'] = time.time()
        with open(os.path.join(path, 'result.json'), 'w') as f:
            json.dump(result, f, ensure_ascii=False, indent=1)

    def loop(self):
        self.wait_for_gripper()
        wanted = [i for i in self.trials if i > 0]
        base_dir, base_task = self.output_dir, self.runner.task
        for r in self.rounds:
            if r > 0:
                self.output_dir = os.path.join(base_dir, f'r{r}')
                print(f'=== {r}回目', flush=True)
            os.makedirs(self.output_dir, exist_ok=True)
            for k, (name, port) in enumerate(zip(self.policy_names, self.policy_ports)):
                task = self.policy_tasks[k] if k < len(self.policy_tasks) else ''
                self.runner.task = task or base_task
                for i, (x, y, yaw) in enumerate(self.positions, start=1):
                    if wanted and i not in wanted:
                        continue
                    if not rclpy.ok():
                        return
                    self.trial(name, int(port), i, x, y, yaw)
        self.runner.task = base_task
        # 持ったまま終わると、コントローラを戻す時に始める姿勢で離して車体の上や脇に落とし、次は人が置き直すことになる。
        if self.holding_block():
            x, y, yaw = self.positions[0]
            ok, message = self.place_at(x, y, math.radians(yaw))
            if not ok:
                print(f'最後に積み木を置けなかった({message})', flush=True)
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
