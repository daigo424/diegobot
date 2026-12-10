"""学習したポリシーでつかむ動作を、MoveItのつかむ動作と同じPickObjectのアクションとして出す(DifyのpickからVLAで
つかむため)。推論はpolicy_runnerと同じく開発機のpolicy_serverに頼む。"""
import threading
import time

import rclpy
from amr_interfaces.action import PickObject
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.signals import SignalHandlerOptions

from amr_teleop.policy_runner import PolicyRunner


class VlaPickServer(PolicyRunner):
    def __init__(self):
        super().__init__()
        self.move_timeout = self.declare_parameter('move_timeout', 20.0).value
        self.busy = threading.Lock()
        ActionServer(self, PickObject, '/vla/pick', self.execute, callback_group=ReentrantCallbackGroup(),
                     goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT)

    def accept(self, _):
        return GoalResponse.REJECT if self.busy.locked() else GoalResponse.ACCEPT

    def wait_idle(self, timeout, goal_handle=None):
        end = time.monotonic() + timeout
        while self.running and time.monotonic() < end:
            if goal_handle is not None and goal_handle.is_cancel_requested:
                self.stop()
            time.sleep(0.1)
        return not self.running

    def move_home(self):
        self.go_home()
        return self.wait_idle(self.move_timeout)

    def execute(self, goal_handle):
        result = PickObject.Result()
        with self.busy:
            try:
                code, message = self.pick(goal_handle)
            finally:
                self.restore()
        result.error_code, result.message = code, message
        if code == PickObject.Result.CANCELED:
            goal_handle.canceled()
        else:
            goal_handle.succeed()
        return result

    def pick(self, goal_handle):
        stage = lambda name: goal_handle.publish_feedback(PickObject.Feedback(stage=name))  # noqa: E731
        stage('opening')
        if not self.move_home():
            return PickObject.Result.EXECUTION_FAILED, 'could not move the arm to the start pose'
        stage('grasping')
        self.start()
        if not self.running:
            return PickObject.Result.EXECUTION_FAILED, f'the policy did not start ({self.stop_reason or "see the log"})'
        self.wait_idle(self.max_duration + 5.0, goal_handle)
        if goal_handle.is_cancel_requested:
            return PickObject.Result.CANCELED, 'canceled'
        if self.stop_reason is not None:
            return PickObject.Result.EXECUTION_FAILED, f'{self.stop_reason} stopped arriving'
        height = self.fingertip_height()
        if self.holding() and height is not None and height > self.lift_height:
            return PickObject.Result.SUCCESS, f'picked up with the learned policy ({self.task})'
        # つかめなかった物を次のつかむ動作や近づく動作で見つけられるよう、腕を始める姿勢へ戻しておく。
        # 始める姿勢のグリッパーは半ば閉じていて持っているように見えるため、開いておく。
        self.move_home()
        self.open_gripper()
        self.wait_idle(self.move_timeout)
        return PickObject.Result.GRASP_FAILED, 'the learned policy did not lift the object'


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = VlaPickServer()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            threading.Thread(target=executor.spin, daemon=True).start()
            node.stop()
            node.restore()
            executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
