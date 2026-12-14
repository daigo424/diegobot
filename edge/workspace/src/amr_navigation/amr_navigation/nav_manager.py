"""地図を作る(mapping.launch.py)か、保存した地図で走る(navigation.launch.py)かを、アプリから選んで起動し直す。

~/command(String、JSON {mode: mapping|navigation|stopped, map: 名前})で切り替え、~/state(String、JSON)で
今の状態と保存してある地図の一覧を知らせる。2つは同時に動かせない(どちらもmap→odomを出す)。
"""
import json
import os
import re
import signal
import subprocess
import threading

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
LAUNCH = {'mapping': 'mapping.launch.py', 'navigation': 'navigation.launch.py'}
NAME = re.compile(r'^[A-Za-z0-9_-]{1,32}$')


class NavManager(Node):
    def __init__(self):
        super().__init__('nav_manager')
        self.maps_dir = self.declare_parameter('maps_dir', '/data/nav/maps').value
        self.stop_timeout = self.declare_parameter('stop_timeout', 20.0).value
        mode = self.declare_parameter('mode', 'stopped').value
        name = self.declare_parameter('map_name', '').value
        self.lock = threading.Lock()
        self.child = None
        self.mode, self.map, self.error = 'stopped', '', ''
        self.state_pub = self.create_publisher(String, '~/state', LATCHED)
        self.create_subscription(String, '~/command', self.on_command, 10)
        self.create_timer(2.0, self.watch)
        if mode != 'stopped':
            threading.Thread(target=self.switch, args=(mode, name), daemon=True).start()
        else:
            self.publish_state()

    def maps(self):
        if not os.path.isdir(self.maps_dir):
            return []
        return sorted(d for d in os.listdir(self.maps_dir)
                      if os.path.exists(os.path.join(self.maps_dir, d, 'raw.npz')))

    def publish_state(self):
        self.state_pub.publish(String(data=json.dumps(
            {'mode': self.mode, 'map': self.map, 'maps': self.maps(), 'error': self.error})))

    def on_command(self, msg):
        try:
            data = json.loads(msg.data)
            mode, name = str(data['mode']), str(data.get('map', ''))
        except (ValueError, KeyError, TypeError):
            self.get_logger().warn(f'ignoring malformed command: {msg.data}')
            return
        threading.Thread(target=self.switch, args=(mode, name), daemon=True).start()

    def switch(self, mode, name):
        if not self.lock.acquire(blocking=False):
            self.error = 'still switching; try again'
            self.publish_state()
            return
        try:
            self.error = ''
            if mode not in LAUNCH and mode != 'stopped':
                self.error = f'unknown mode {mode}'
            elif mode != 'stopped' and not NAME.match(name):
                self.error = 'map names use letters, digits, - and _ only'
            elif mode == 'navigation' and name not in self.maps():
                self.error = f'no saved map named {name}; make it first'
            if self.error:
                self.publish_state()
                return
            self.mode = 'stopping'
            self.publish_state()
            self.stop_child()
            self.mode, self.map = 'stopped', ''
            if mode != 'stopped':
                self.get_logger().info(f'starting {mode} on {name}')
                # 子のlaunchとその下のノードをまとめて止められるよう、別のプロセスグループにする。
                self.child = subprocess.Popen(['ros2', 'launch', 'amr_navigation', LAUNCH[mode], f'map_name:={name}'],
                                              start_new_session=True)
                self.mode, self.map = mode, name
            self.publish_state()
        finally:
            self.lock.release()

    def stop_child(self):
        child, self.child = self.child, None
        if child is None or child.poll() is not None:
            return
        os.killpg(child.pid, signal.SIGINT)
        try:
            child.wait(self.stop_timeout)
        except subprocess.TimeoutExpired:
            self.get_logger().warn('launch did not stop in time; killing it')
            os.killpg(child.pid, signal.SIGKILL)
            child.wait()

    def watch(self):
        if self.lock.locked():
            return
        if self.child is not None and self.child.poll() is not None:
            self.error = f'{self.mode} stopped by itself (exit {self.child.returncode})'
            self.child, self.mode, self.map = None, 'stopped', ''
        self.publish_state()


def main():
    rclpy.init()
    node = NavManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.stop_child()
        node.destroy_node()
        rclpy.try_shutdown()
