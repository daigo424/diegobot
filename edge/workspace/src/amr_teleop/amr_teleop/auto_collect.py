"""MoveItのつかむ・置く動作で、積み木をランダムな場所・向きに置いてはつかむのを繰り返し、つかむ所をエピソードとして記録する。

記録の形はrecord_episodesと同じ。アクションはリーダーの角度の代わりに、アームのコントローラの目標と
グリッパーへの指令を/auto_collect/actionに出して記録する。
"""
import copy
import math
import os
import random
import sys
import threading
import time

import rclpy
from amr_interfaces.action import BackUp, PickObject, PlaceObject
from amr_manipulation.ros_util import move_joints
from control_msgs.action import FollowJointTrajectory, GripperCommand
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import PointStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from amr_teleop.collect_video import CollectVideo
from amr_teleop.record_episodes import EpisodeRecorder

ACTION_TOPIC = '/auto_collect/action'
ARM_JOINTS = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']
PICK_NAMES = {v: k for k, v in vars(PickObject.Result).items() if k.isupper() and isinstance(v, int)}
PLACE_NAMES = {v: k for k, v in vars(PlaceObject.Result).items() if k.isupper() and isinstance(v, int)}


def wait_future(future, timeout):
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    return future.result() if done.wait(timeout) else None


class AutoCollector(Node):
    def __init__(self, recorder):
        super().__init__('auto_collect')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.recorder = recorder
        self.video = None
        self.count = p('count', 50)
        # 頭部カメラで測るのと同じ言い方でつかむ。
        self.queries = recorder.object_queries
        if not self.queries:
            raise ValueError('object (what to pick, e.g. "blue block") is required')
        self.color = p('color', 'blue')
        self.x_range = p('x_range', [0.10, 0.22])
        self.y_range = p('y_range', [0.04, 0.16])
        self.yaw_range = p('yaw_range', [-math.pi / 2, math.pi / 2])
        # 置く場所が車体にめり込まず、指が閉じる長い側面と車体の間に指1枚分の隙間が残るようにする。
        self.chassis_front_x = p('chassis_front_x', 0.069)
        self.block_size = p('block_size', [0.06, 0.03])
        self.jaw_room = p('jaw_room', 0.012)
        # 積み木の手前の端を車体からこれだけ離す。近いと手前が車体の板の陰になり、頭部カメラで丸ごと測れない。
        self.view_gap = p('view_gap', 0.02)
        self.check_regrasp = True
        # 測った物がこの距離以内なら、直前に置いた積み木とみなす。
        self.placed_gate = p('placed_gate', 0.03)
        # 頭部カメラで測った大きさがこの範囲なら、寝た積み木を丸ごと測れたとみなす。一部しか測れないと向きを取り違え、
        # 長い辺を挟もうとする。
        self.long_range = p('long_range', [0.045, 0.08])
        self.short_range = p('short_range', [0.02, 0.045])
        self.max_height = p('max_height', 0.045)
        self.measure_attempts = p('measure_attempts', 3)
        # 頭部カメラで積み木を測る間、アームを視界からよける姿勢(manipulatorのhead_view_joints)。
        self.view_pose = p('view_pose', [-0.6, -1.65, 1.4, 0.8519, -1.5708])
        self.floor_z = p('floor_z', -0.00945)
        # policy_runnerのhome_poseと同じ。ポリシーを動かす時と同じ姿勢から記録を始める。
        self.home_pose = p('home_pose', [0.0, -1.6, 1.33, 1.39, -1.46, 0.0])
        self.gripper_open = p('gripper_open', 0.7)
        self.gripper_close = p('gripper_close', -0.1745)
        self.max_failures = p('max_failures', 3)
        # 車体のすぐ前へ押された積み木はつかめないため、これだけ下がってつかみ直す(make behaviorsで起動したときだけ)。
        self.back_up_distance = p('back_up_distance', 0.1)
        self.return_margin = p('return_margin', 0.02)
        seed = p('seed', 0)
        self.rng = random.Random(seed or None)

        self.arm_reference = None
        self.gripper_target = None
        self.gripper_now = None
        self.placed = None
        # 前回の記録で最後に置いた位置・向き(x, y, yaw)。続きから始めるときに、測れなかったら使う。
        initial = list(p('initial_placed', [0.0]))
        if len(initial) == 3:
            self.placed = {'x': initial[0], 'y': initial[1], 'yaw': initial[2], 'frame': 'base_link'}
        self.stages = []
        self.lifted = False
        self.target_from_placed = False
        self.backed = 0.0
        self.pick = ActionClient(self, PickObject, '/manipulator/pick')
        self.back_up_client = ActionClient(self, BackUp, '/behavior_server/back_up')
        self.place = ActionClient(self, PlaceObject, '/manipulator/place')
        self.move_group = ActionClient(self, MoveGroup, '/move_action')
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_group_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, GripperCommand, '/grip_group_controller/gripper_cmd')
        self.action_pub = self.create_publisher(JointState, ACTION_TOPIC, 10)
        self.create_subscription(JointTrajectoryControllerState, '/arm_group_controller/controller_state',
                                 self.on_arm_state, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, qos_profile_sensor_data)
        self.create_timer(1.0 / 50.0, self.publish_action)

    def on_arm_state(self, msg):
        ref = dict(zip(msg.joint_names, msg.reference.positions))
        if all(j in ref for j in ARM_JOINTS):
            self.arm_reference = [ref[j] for j in ARM_JOINTS]

    def on_joint_states(self, msg):
        pos = dict(zip(msg.name, msg.position))
        if 'gripper' in pos:
            self.gripper_now = pos['gripper']

    def publish_action(self):
        if self.arm_reference is None:
            return
        gripper = self.gripper_target if self.gripper_target is not None else self.gripper_now
        if gripper is None:
            return
        msg = JointState(name=ARM_JOINTS + ['gripper'], position=self.arm_reference + [gripper])
        msg.header.stamp = self.get_clock().now().to_msg()
        self.action_pub.publish(msg)

    def show(self, status):
        if self.video is not None:
            self.video.set_status(status)

    def show_progress(self, saved, failed):
        if self.video is not None:
            episode = os.path.basename(self.recorder.next_episode_dir())
            self.video.set_progress(f'saved {saved}/{self.count}  failed {failed}  next {episode}')

    # --- 動作 ---

    def move_arm(self, pose, name):
        code = move_joints(self.move_group, 'arm_group', ARM_JOINTS, dict(zip(ARM_JOINTS, pose[:5])), 0.5,
                           execute_client=self.arm)
        if code != MoveItErrorCodes.SUCCESS:
            print(f'MoveItで{name}へ動かせなかった(error code {code})', flush=True)
        return code == MoveItErrorCodes.SUCCESS

    def go_home(self):
        self.show('home')
        if not self.move_arm(self.home_pose, '始める姿勢'):
            return False
        goal = GripperCommand.Goal()
        goal.command.position = float(self.home_pose[5])
        self.gripper_target = None
        if not self.grip.wait_for_server(timeout_sec=3.0):
            return False
        handle = wait_future(self.grip.send_goal_async(goal), 5.0)
        return handle is not None and handle.accepted and wait_future(handle.get_result_async(), 10.0) is not None

    def random_pose(self):
        length, width = self.block_size
        while True:
            x, y, yaw = (self.rng.uniform(*r) for r in (self.x_range, self.y_range, self.yaw_range))
            reach_back = length / 2 * abs(math.cos(yaw)) + width / 2 * abs(math.sin(yaw))
            jaw_back = (width / 2 + self.jaw_room) * abs(math.sin(yaw))
            if x - reach_back >= self.chassis_front_x + self.view_gap and x - jaw_back >= self.chassis_front_x:
                return x, y, yaw

    def target(self):
        """頭部カメラで測った物のうち、置く範囲の近くにあり、寝た積み木らしい大きさの、確信度が一番高い物と、
        見つからなければその理由。"""
        margin = 0.05
        best, reason = None, '頭部カメラで範囲の中に見つからない'
        for o in self.recorder.found_objects:
            if not o.obb_valid or o.position.header.frame_id != 'base_link':
                continue
            c = o.obb_pose.pose.position
            if not (self.x_range[0] - margin <= c.x <= self.x_range[1] + margin
                    and self.y_range[0] - margin <= c.y <= self.y_range[1] + margin):
                continue
            e = o.obb_extents
            long, short = max(e.x, e.y), min(e.x, e.y)
            if e.z > self.max_height or not (self.long_range[0] <= long <= self.long_range[1]
                                             and self.short_range[0] <= short <= self.short_range[1]):
                reason = (f'測った大きさが寝た積み木らしくない({long * 100:.1f}×{short * 100:.1f}×{e.z * 100:.1f}cm。'
                          f'立っているか、一部しか測れていない)')
                continue
            if best is None or o.score > best.score:
                best = o
        return best, reason

    def measure(self):
        """アームを頭部カメラの視界からよけて積み木を測る。測り直してもだめなら(None, 理由)。"""
        self.target_from_placed = False
        self.show('measure with head camera')
        if not self.move_arm(self.view_pose, '頭部カメラの視界からよける姿勢'):
            return None, 'アームをよけられない'
        reason = ''
        for _ in range(self.measure_attempts):
            if not self.recorder.prepare():
                return None, '頭部を記録の向きにできない'
            target, reason = self.target()
            if target is not None:
                return target, ''
            print(f'測り直す({reason})', flush=True)
        target = self.placed_target()
        if target is not None:
            print('丸ごと測れないため、直前に置いた位置・向きと積み木の寸法でつかむ', flush=True)
            return target, ''
        return None, reason

    def placed_target(self, measured_position=False):
        """頭部カメラで測った物が直前に置いた位置の近くにあれば、置いた位置(measured_positionなら測った位置)・
        置いた向きと積み木の寸法に直した物。"""
        if self.placed is None:
            return None
        near = [o for o in self.recorder.found_objects if o.obb_valid and o.position.header.frame_id == 'base_link'
                and math.hypot(o.obb_pose.pose.position.x - self.placed['x'],
                               o.obb_pose.pose.position.y - self.placed['y']) <= self.placed_gate]
        if not near:
            return None
        target = copy.deepcopy(max(near, key=lambda o: o.score))
        pose = target.obb_pose.pose
        if not measured_position:
            pose.position.x, pose.position.y = self.placed['x'], self.placed['y']
        yaw = self.placed['yaw']
        pose.orientation.x = pose.orientation.y = 0.0
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        target.obb_extents.x, target.obb_extents.y = self.block_size
        self.target_from_placed = True
        return target

    def on_pick_feedback(self, msg):
        stage = msg.feedback.stage
        self.stages.append([stage, round(time.time(), 3)])
        recording = self.recorder.writer is not None or stage == 'opening'
        self.show(f'pick: {stage}' + ('  [REC]' if recording and stage != 'retreating' else ''))
        if stage == 'opening':
            self.gripper_target = self.gripper_open
            self.recorder.begin()
        elif stage == 'closing':
            self.gripper_target = self.gripper_close
        elif stage == 'retreating' and self.recorder.writer is not None:
            self.lifted = self.recorder.stop(keep=True, success=True) is not None

    def run_pick(self, target):
        goal = PickObject.Goal(queries=self.queries, color=self.color, target_object=target)
        self.stages = []
        self.lifted = False
        self.recorder.extra = {
            'collector': 'auto_collect', 'action_topic': ACTION_TOPIC,
            'placed': self.placed, 'stages': self.stages, 'target_from_placed': self.target_from_placed,
            'target': {'label': target.label, 'score': round(target.score, 3),
                       'obb_position': [round(v, 4) for v in (target.obb_pose.pose.position.x,
                                                              target.obb_pose.pose.position.y,
                                                              target.obb_pose.pose.position.z)]},
        }
        self.show('pick: start')
        if not self.pick.wait_for_server(timeout_sec=3.0):
            raise RuntimeError('/manipulator/pick がない(make manipulationを起動する)')
        handle = wait_future(self.pick.send_goal_async(goal, feedback_callback=self.on_pick_feedback), 10.0)
        if handle is None or not handle.accepted:
            raise RuntimeError('つかむ動作が受け付けられなかった')
        res = wait_future(handle.get_result_async(), 120.0)
        code = res.result.error_code if res else None
        if self.recorder.writer is not None:
            self.recorder.extra['pick_error'] = PICK_NAMES.get(code, 'NO_RESULT')
            self.recorder.stop(keep=True, success=False)
        self.gripper_target = None
        return code, (res.result.message if res else 'no result')

    def run_place(self):
        for _ in range(5):
            x, y, yaw = self.random_pose()
            goal = PlaceObject.Goal(use_yaw=True, yaw=yaw, check_regrasp=self.check_regrasp)
            self.show(f'place at x={x:.3f} y={y:.3f} yaw={math.degrees(yaw):+.0f}deg')
            goal.position = PointStamped()
            goal.position.header.frame_id = 'base_link'
            goal.position.point.x, goal.position.point.y, goal.position.point.z = x, y, self.floor_z
            handle = wait_future(self.place.send_goal_async(goal), 10.0)
            if handle is None or not handle.accepted:
                raise RuntimeError('置く動作が受け付けられなかった')
            res = wait_future(handle.get_result_async(), 120.0)
            code = res.result.error_code if res else None
            if code == PlaceObject.Result.SUCCESS:
                self.placed = {'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yaw, 4), 'frame': 'base_link'}
                print(f'置いた: x={x:.3f} y={y:.3f} 向き{math.degrees(yaw):+.0f}°', flush=True)
                return True
            print(f'置けなかった({PLACE_NAMES.get(code, "NO_RESULT")}: {res.result.message if res else ""})、'
                  f'別の場所にする', flush=True)
            if code != PlaceObject.Result.OUT_OF_REACH:
                return False
        return False

    def back_up(self, distance):
        """車体をまっすぐdistanceだけ下げ(負なら前へ出し)、下がった距離を返す。"""
        if not self.back_up_client.wait_for_server(timeout_sec=1.0):
            print('/behavior_server/back_up がないので下がれない(make manipulationの代わりにmake behaviorsで起動する)',
                  flush=True)
            return 0.0
        self.show(f'back up {distance:+.2f} m')
        handle = wait_future(self.back_up_client.send_goal_async(BackUp.Goal(distance=float(distance))), 10.0)
        if handle is None or not handle.accepted:
            print('下がる動作が受け付けられなかった', flush=True)
            return 0.0
        res = wait_future(handle.get_result_async(), 60.0)
        traveled = res.result.traveled if res else 0.0
        self.backed += traveled
        print(f'車体を{"下げた" if distance > 0 else "戻した"}({res.result.message if res else "no result"})', flush=True)
        # 置いた位置は動く前の車体から見た値なので、もう使えない。
        self.placed = None
        return traveled

    def back_up_once(self):
        """まだ下がっていなければ下がり、下がれたかを返す。"""
        return self.backed < self.back_up_distance / 2 and self.back_up(self.back_up_distance) > 0.0

    def return_forward(self):
        """積み木を持っている間に、下がった分だけ前へ戻る(床の積み木を押さないよう、持っている時だけ呼ぶ)。"""
        if self.backed > 0.02:
            # back_upは残りが許容差(distance_tolerance)以内になると止まるので、その分を足さないと毎回手前で止まり車体が後ろへずれていく。
            self.back_up(-(self.backed + self.return_margin))

    def ask(self, text):
        print(f'{text} 直したらEnter、やめるならq+Enter', flush=True)
        self.show('WAITING FOR HUMAN')
        return sys.stdin.readline().strip().lower() != 'q'

    def loop(self):
        print(f'積み木を車体の前(x {self.x_range[0]:.2f}〜{self.x_range[1]:.2f}・y {self.y_range[0]:.2f}〜'
              f'{self.y_range[1]:.2f}m)に置いてEnter。{self.count}本保存したら止まる。Ctrl+Cで中断', flush=True)
        self.show('WAITING FOR HUMAN (place the block)')
        if not sys.stdin.readline():
            return
        failures = 0
        saved = 0
        failed_total = 0
        self.show_progress(saved, failed_total)
        while saved < self.count and rclpy.ok():
            target, message = self.measure()
            if not self.go_home():
                print('始める姿勢へ動かせなかったので止める', flush=True)
                return
            self.lifted = False
            code = None
            if target is not None:
                code, message = self.run_pick(target)
                retry = None if self.target_from_placed else self.placed_target(measured_position=True)
                if code == PickObject.Result.OUT_OF_REACH and retry is not None:
                    # 測った向きだと手首のひねりが届かない・当たることがある。置いた向きなら置けた姿勢でつかめる。
                    print(f'つかめなかった({message})。直前に置いた向きでつかみ直す', flush=True)
                    code, message = self.run_pick(retry)
            if self.lifted and code != PickObject.Result.SUCCESS:
                # 持ち上げるまでは記録できている。失敗の後始末でグリッパーが開き積み木は落ちたので、置かずに次へ進む。
                saved += 1
                failures = 0
                self.placed = None
                self.show_progress(saved, failed_total)
                print(f'成功 {saved}/{self.count}(持ち上げた後に失敗した: {message}。置かずに続ける)', flush=True)
                continue
            if not self.lifted and code in (None, PickObject.Result.NOT_FOUND, PickObject.Result.OUT_OF_REACH) \
                    and self.back_up_once():
                print(f'つかめなかった({message})。車体を下げてつかみ直す', flush=True)
                continue
            if code != PickObject.Result.SUCCESS:
                failures += 1
                failed_total += 1
                self.show_progress(saved, failed_total)
                print(f'つかめなかった({PICK_NAMES.get(code, "NO_RESULT")}: {message})', flush=True)
                # 失敗でずれた積み木は、置いた位置と違う所にある。
                self.placed = None
                if failures >= self.max_failures:
                    if not self.ask(f'{failures}回続けて失敗した。積み木を範囲に置き直す。'):
                        return
                    failures = 0
                continue
            failures = 0
            saved += 1
            self.show_progress(saved, failed_total)
            print(f'成功 {saved}/{self.count}', flush=True)
            self.return_forward()
            if not self.run_place():
                if not self.ask('置けなかった。積み木を手で範囲に置き直す。'):
                    return
                self.placed = None
        self.show('done')
        print(f'{saved}本保存した', flush=True)


def main():
    rclpy.init()
    recorder = EpisodeRecorder(parameter_overrides=[
        Parameter('topics', value=['/head_camera/color/image_raw/compressed',
                                   '/camera/camera/color/image_raw/compressed', '/joint_states', ACTION_TOPIC]),
        Parameter('extra_topics', value=['/arm_group_controller/controller_state']),
        Parameter('extra_types', value=['control_msgs/msg/JointTrajectoryControllerState']),
    ])
    node = AutoCollector(recorder)
    dataset = os.path.basename(recorder.root)
    node.video = CollectVideo(f'auto_collect  dataset={dataset}  task="{recorder.task}"',
                              os.path.join('/data/vla/collect_videos', dataset))
    executor = MultiThreadedExecutor()
    executor.add_node(recorder)
    executor.add_node(node)
    executor.add_node(node.video)
    spin = threading.Thread(target=executor.spin, daemon=True)
    spin.start()
    try:
        node.loop()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        print(e, flush=True)
    finally:
        if recorder.writer is not None:
            recorder.stop(keep=False)
        node.video.close()
        node.video.destroy_node()
        node.destroy_node()
        recorder.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
