"""学習したポリシーに、ランダムな場所・向きに置いた積み木をつかませ、成功・失敗のどちらもエピソードとして記録する。

ポリシーが行き詰まる(腕が止まる・時間内に持ち上げない)と、MoveItのつかむ動作に替わってつかみ直し、
その動作も別のエピソード(kind=intervention)として記録する。記録の形はauto_collectと同じで、
episode.jsonのsuccess・kind・stopで、価値関数の学習やデータの選び分けができるようにする。
"""
import math
import os
import threading
import time

import rclpy
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState

from amr_teleop.auto_collect import ACTION_TOPIC, AutoCollector
from amr_teleop.auto_eval import AutoEval
from amr_teleop.collect_video import CollectVideo
from amr_teleop.policy_runner import PolicyClient, PolicyRunner
from amr_teleop.record_episodes import EpisodeRecorder


class AutoRollout(AutoEval):
    def __init__(self, recorder, runner):
        super().__init__(recorder, runner)
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        runner.stall_after = p('stall_after', 8.0)
        runner.stall_window = p('stall_window', 3.0)
        runner.stall_motion = p('stall_motion', 0.05)
        # 記録で成功した本は14〜24秒で持ち上げている。これを過ぎても持ち上げなければ行き詰まりとして替わる。
        runner.max_duration = p('stall_deadline', 22.0)
        runner.action_pub = runner.create_publisher(JointState, ACTION_TOPIC, 10)
        # 失敗を増やすため、hard_ratioの割合の本は車体に近い場所(hard_x_range)に、横向き(向きの大きさがhard_yaw_deg)で置く。
        self.hard_ratio = p('hard_ratio', 0.0)
        self.hard_x_range = p('hard_x_range', [0.10, 0.13])
        self.hard_yaw_deg = p('hard_yaw_deg', [30.0, 60.0])
        self.hard = False
        self.record_pick = False
        self.policy_recording = False
        self.intervention_of = None

    def publish_action(self):
        # ポリシーの本を記録している間は、policy_runnerが送った目標だけを動作とする(止まったコントローラの目標は古い)。
        if not self.policy_recording:
            super().publish_action()

    def on_pick_feedback(self, msg):
        if self.record_pick:
            AutoCollector.on_pick_feedback(self, msg)
        else:
            super().on_pick_feedback(msg)

    def run_pick(self, target):
        if self.record_pick:
            self.recorder.extra = {
                'collector': 'auto_rollout', 'action_topic': ACTION_TOPIC, 'kind': 'intervention',
                'intervention_of': self.intervention_of, 'color': self.color,
                'success': True,
            }
        self.lifted = False
        code, message = super().run_pick(target)
        if self.recorder.writer is not None:
            # 持ち上げる前に失敗したつかむ動作は、やり直しのお手本にならない。
            self.recorder.stop(keep=False)
        self.gripper_target = None
        return code, message

    def random_pose(self):
        if not self.hard:
            return super().random_pose()
        default = self.x_range, self.yaw_range
        yaw = [math.radians(d) for d in self.hard_yaw_deg]
        self.x_range, self.yaw_range = self.hard_x_range, yaw
        try:
            x, y, yaw = super().random_pose()
        finally:
            self.x_range, self.yaw_range = default
        return x, y, yaw if self.rng.random() < 0.5 else -yaw

    def run_place(self):
        self.hard = self.rng.random() < self.hard_ratio
        # 車体に近い所は、置いた所から少し手前でも真上からつかめるかの確かめにほぼ通らない。
        # 試した後の拾い直しは、下がってからつかみ直す(acquire)ので確かめを外す。
        self.check_regrasp = not self.hard
        if super().run_place():
            return True
        if not self.hard:
            return False
        # 難しい置き方が5回とも置けなければ、いつもの範囲で置く(持ったまま開いて落とさないように)。
        print('難しい置き方で置けないので、いつもの範囲で置く', flush=True)
        self.hard = False
        self.check_regrasp = True
        return super().run_place()

    def wait_for_human(self, reason):
        """積み木を人に置き直してもらう。開発機の側で頼みのファイルを消すまで待つ。"""
        request = os.path.join(self.output_dir, 'need_human')
        with open(request, 'w') as f:
            f.write(reason)
        print(f'人の手が要る: {reason}。積み木を車体の前に寝かせて置き、{request} を消すと続ける', flush=True)
        self.show('WAITING FOR HUMAN')
        while os.path.exists(request):
            if not rclpy.ok():
                raise RuntimeError('止めた')
            time.sleep(2.0)
        self.placed = None

    def place_block(self):
        while True:
            if self.holding_block() or self.acquire():
                if self.run_place():
                    return
                # ポリシーが持ち上げて止めた姿勢が車体の近くで低いと、置く所の真上へ動く計画を始められない。
                if self.holding_block() and self.go_home() and self.run_place():
                    return
                self.open_gripper()
                self.wait_for_human('積み木を置けなかった')
            else:
                self.wait_for_human('積み木をMoveItでつかめない')

    def rollout(self, name, port):
        """1本試して記録する。成功か、記録を捨てたならNone。"""
        if not self.go_home():
            raise RuntimeError('始める姿勢へ動かせない')
        if not self.recorder.prepare():
            raise RuntimeError('頭部を記録の向きにできない')
        extra = {'collector': 'auto_rollout', 'action_topic': ACTION_TOPIC, 'kind': 'policy', 'policy': name,
                 'color': self.color, 'placed': self.placed, 'hard': self.hard}
        self.recorder.extra = extra
        self.policy_recording = True
        self.recorder.begin()
        episode = os.path.basename(self.recorder.episode_dir)
        self.show(f'policy {name}  [REC]')
        ran = self.run_policy(port)
        r = self.runner
        height = r.fingertip_height()
        holding = r.holding()
        if r.stop_reason is not None or not ran:
            self.recorder.stop(keep=False)
            self.policy_recording = False
            r.restore()
            if not holding:
                self.open_gripper()
            if r.stop_reason != 'wrist camera' or not self.restart_wrist_camera():
                raise RuntimeError(f'{r.stop_reason} が途切れて戻らないので止める')
            return None
        success = bool(holding and height is not None and height > r.lift_height)
        extra.update({'success': success, 'stop': 'lifted' if r.lifted_stop else 'stalled' if r.stalled else 'timeout',
                      'fingertip_height': height})
        self.recorder.stop(keep=True, success=True)
        self.policy_recording = False
        r.restore()
        print(f'{episode}: {"成功" if success else "失敗"}({extra["stop"]})', flush=True)
        if not success:
            if not holding:
                self.open_gripper()
            self.intervene(episode)
        return success

    def intervene(self, episode):
        """行き詰まった所からMoveItでつかみ直し、その動作を記録する。"""
        self.show('intervention')
        self.record_pick = True
        self.intervention_of = episode
        try:
            ok = self.acquire()
        finally:
            self.record_pick = False
        if not ok:
            self.wait_for_human('行き詰まった後、MoveItでもつかめない')

    def loop(self):
        name, port = self.policy_names[0], int(self.policy_ports[0])
        self.wait_for_gripper()
        done = succeeded = 0
        self.show_progress(done, 0)
        while done < self.count and rclpy.ok():
            self.place_block()
            result = self.rollout(name, port)
            if result is None:
                continue
            done += 1
            succeeded += result
            self.show_progress(done, done - succeeded)
            print(f'{done}/{self.count}本 成功{succeeded}', flush=True)
        if self.holding_block():
            self.run_place()
        self.show('done')
        print(f'{done}本記録した(成功{succeeded})', flush=True)


def main():
    rclpy.init()
    recorder = EpisodeRecorder(parameter_overrides=[
        Parameter('topics', value=['/head_camera/color/image_raw/compressed',
                                   '/camera/camera/color/image_raw/compressed', '/joint_states', ACTION_TOPIC]),
        Parameter('extra_topics', value=['/arm_group_controller/controller_state', '/arm_teleop_controller/commands']),
        Parameter('extra_types', value=['control_msgs/msg/JointTrajectoryControllerState',
                                        'std_msgs/msg/Float64MultiArray']),
    ])
    runner = PolicyRunner()
    node = AutoRollout(recorder, runner)
    os.makedirs(node.output_dir, exist_ok=True)
    dataset = os.path.basename(recorder.root)
    node.video = CollectVideo(f'auto_rollout  dataset={dataset}  policy={node.policy_names[0]}',
                              os.path.join('/data/vla/collect_videos', dataset))
    executor = MultiThreadedExecutor()
    for n in (recorder, runner, node, node.video):
        executor.add_node(n)
    threading.Thread(target=executor.spin, daemon=True).start()
    try:
        node.loop()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except RuntimeError as e:
        print(e, flush=True)
    finally:
        if recorder.writer is not None:
            recorder.stop(keep=False)
        runner.restore()
        node.video.close()
        for n in (node.video, node, runner, recorder):
            n.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
