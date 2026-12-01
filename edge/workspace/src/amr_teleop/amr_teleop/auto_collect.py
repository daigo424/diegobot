"""MoveItのつかむ・置く動作で、積み木をランダムな場所・向きに置いてはつかむのを繰り返し、つかむ所をエピソードとして記録する。

記録の形はrecord_episodesと同じ。アクションはリーダーの角度の代わりに、アームのコントローラの目標と
グリッパーへの指令を/auto_collect/actionに出して記録する。
"""
import math
import random
import sys
import threading
import time

import rclpy
from amr_interfaces.action import PickObject, PlaceObject
from control_msgs.action import FollowJointTrajectory, GripperCommand
from control_msgs.msg import JointTrajectoryControllerState
from geometry_msgs.msg import PointStamped
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

from amr_teleop.arm_control import move_head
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
        self.floor_z = p('floor_z', -0.00945)
        # policy_runnerのhome_poseと同じ。ポリシーを動かす時と同じ姿勢から記録を始める。
        self.home_pose = p('home_pose', [0.0, -1.6, 1.33, 1.39, -1.46, 0.0])
        self.gripper_open = p('gripper_open', 0.7)
        self.gripper_close = p('gripper_close', -0.1745)
        self.max_failures = p('max_failures', 3)
        seed = p('seed', 0)
        self.rng = random.Random(seed or None)

        self.arm_reference = None
        self.gripper_target = None
        self.gripper_now = None
        self.placed = None
        self.stages = []
        self.pick = ActionClient(self, PickObject, '/manipulator/pick')
        self.place = ActionClient(self, PlaceObject, '/manipulator/place')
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

    # --- 動作 ---

    def go_home(self):
        if not move_head(self.arm, ARM_JOINTS, self.home_pose[:5], seconds=2.0):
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
            if x - reach_back >= self.chassis_front_x + 0.002 and x - jaw_back >= self.chassis_front_x:
                return x, y, yaw

    def target(self):
        """頭部カメラで測った物のうち、置く範囲の近くにある確信度が一番高い物。"""
        margin = 0.05
        best = None
        for o in self.recorder.found_objects:
            if not o.obb_valid or o.position.header.frame_id != 'base_link':
                continue
            c = o.obb_pose.pose.position
            if not (self.x_range[0] - margin <= c.x <= self.x_range[1] + margin
                    and self.y_range[0] - margin <= c.y <= self.y_range[1] + margin):
                continue
            if best is None or o.score > best.score:
                best = o
        return best

    def on_pick_feedback(self, msg):
        stage = msg.feedback.stage
        self.stages.append([stage, round(time.time(), 3)])
        if stage == 'opening':
            self.gripper_target = self.gripper_open
            self.recorder.begin()
        elif stage == 'closing':
            self.gripper_target = self.gripper_close
        elif stage == 'retreating' and self.recorder.writer is not None:
            self.recorder.stop(keep=True, success=True)

    def run_pick(self, target):
        goal = PickObject.Goal(queries=self.queries, color=self.color, target_object=target)
        self.stages = []
        self.recorder.extra = {
            'collector': 'auto_collect', 'action_topic': ACTION_TOPIC,
            'placed': self.placed, 'stages': self.stages,
            'target': {'label': target.label, 'score': round(target.score, 3),
                       'obb_position': [round(v, 4) for v in (target.obb_pose.pose.position.x,
                                                              target.obb_pose.pose.position.y,
                                                              target.obb_pose.pose.position.z)]},
        }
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
                self.placed = {'x': round(x, 4), 'y': round(y, 4), 'yaw': round(yaw, 4), 'frame': 'base_link'}
                print(f'置いた: x={x:.3f} y={y:.3f} 向き{math.degrees(yaw):+.0f}°', flush=True)
                return True
            print(f'置けなかった({PLACE_NAMES.get(code, "NO_RESULT")}: {res.result.message if res else ""})、'
                  f'別の場所にする', flush=True)
            if code != PlaceObject.Result.OUT_OF_REACH:
                return False
        return False

    def ask(self, text):
        print(f'{text} 直したらEnter、やめるならq+Enter', flush=True)
        return sys.stdin.readline().strip().lower() != 'q'

    def loop(self):
        print(f'積み木を車体の前(x {self.x_range[0]:.2f}〜{self.x_range[1]:.2f}・y {self.y_range[0]:.2f}〜'
              f'{self.y_range[1]:.2f}m)に置いてEnter。{self.count}本保存したら止まる。Ctrl+Cで中断', flush=True)
        if not sys.stdin.readline():
            return
        failures = 0
        saved = 0
        while saved < self.count and rclpy.ok():
            if not self.go_home():
                print('始める姿勢へ動かせなかったので止める', flush=True)
                return
            if not self.recorder.prepare():
                return
            target = self.target()
            if target is None:
                code, message = None, '頭部カメラで範囲の中に見つからない'
            else:
                code, message = self.run_pick(target)
            if code != PickObject.Result.SUCCESS:
                failures += 1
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
            print(f'成功 {saved}/{self.count}', flush=True)
            if not self.run_place():
                if not self.ask('置けなかった。積み木を手で範囲に置き直す。'):
                    return
                self.placed = None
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
    executor = MultiThreadedExecutor()
    executor.add_node(recorder)
    executor.add_node(node)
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
        node.destroy_node()
        recorder.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
