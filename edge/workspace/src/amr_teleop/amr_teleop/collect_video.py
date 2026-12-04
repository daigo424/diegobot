"""自動での記録・評価の間、頭部と手首のカメラを左右に並べたmp4に残す。

画面の上に、データセット名・指示文・何本目か・今の段階を書き込む。段階が変わった時刻は
同じ名前の.csvにも残す(動画の何秒目か)。途中で落ちても前の分が読めるよう、一定の長さで別のファイルに分ける。
"""
import csv
import os
import threading
import time

import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

HEIGHT = 360


class CollectVideo(Node):
    def __init__(self, title, out_dir):
        super().__init__('collect_video')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.fps = p('video_fps', 15.0)
        self.segment_sec = p('video_segment_sec', 600.0)
        self.title = title
        self.out_dir = out_dir
        self.started = time.strftime('%Y%m%d_%H%M%S')
        self.lock = threading.Lock()
        self.frames = {'head': None, 'wrist': None}
        self.status = ''
        self.progress = ''
        self.writer = None
        self.log = None
        self.segment = 0
        self.segment_start = 0.0
        self.frame_count = 0
        self.size = None
        for name, topic in (('head', '/head_camera/color/image_raw/compressed'),
                            ('wrist', '/camera/camera/color/image_raw/compressed')):
            self.create_subscription(CompressedImage, topic, lambda m, n=name: self.on_frame(n, m),
                                     qos_profile_sensor_data)
        self.create_timer(1.0 / self.fps, self.write_frame)

    def on_frame(self, name, msg):
        with self.lock:
            self.frames[name] = (bytes(msg.data), time.time())

    def set_progress(self, text):
        with self.lock:
            self.progress = text
        self.log_status()

    def set_status(self, text):
        with self.lock:
            if text == self.status:
                return
            self.status = text
        self.log_status()

    def log_status(self):
        with self.lock:
            self.write_row()

    def write_row(self):
        if self.log is None:
            return
        self.log[1].writerow([f'{self.frame_count / self.fps:.1f}', time.strftime('%H:%M:%S'),
                              self.progress, self.status])
        self.log[0].flush()

    def decode(self, name, now):
        item = self.frames[name]
        if item is None:
            return None, None
        img = cv2.imdecode(np.frombuffer(item[0], np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return None, None
        img = cv2.resize(img, (round(img.shape[1] * HEIGHT / img.shape[0]), HEIGHT))
        return img, now - item[1]

    def open_segment(self, size):
        self.close_files()
        os.makedirs(self.out_dir, exist_ok=True)
        base = os.path.join(self.out_dir, f'{self.started}_{self.segment:03d}')
        self.writer = cv2.VideoWriter(base + '.mp4', cv2.VideoWriter_fourcc(*'mp4v'), self.fps, size)
        f = open(base + '.csv', 'w', newline='')
        self.log = (f, csv.writer(f))
        self.log[1].writerow(['video_sec', 'clock', 'progress', 'status'])
        self.segment += 1
        self.segment_start = time.time()
        self.frame_count = 0
        self.write_row()

    def write_frame(self):
        now = time.time()
        with self.lock:
            head, head_age = self.decode('head', now)
            wrist, wrist_age = self.decode('wrist', now)
            status, progress = self.status, self.progress
        if head is None:
            return
        # 古い・届かないカメラは、止まった画像のまま気づかないことがないよう印を付ける。
        for img, age in ((head, head_age), (wrist, wrist_age)):
            if img is not None and age > 1.0:
                cv2.putText(img, f'STALE {age:.1f}s', (10, HEIGHT - 15), 0, 0.8, (0, 0, 255), 2)
        if wrist is None:
            wrist = np.zeros((HEIGHT, round(HEIGHT * 4 / 3), 3), np.uint8)
            cv2.putText(wrist, 'NO WRIST IMAGE', (20, HEIGHT // 2), 0, 0.8, (0, 0, 255), 2)
        body = np.hstack([head, wrist])
        bar = np.full((70, body.shape[1], 3), 32, np.uint8)
        cv2.putText(bar, f'{self.title}  {time.strftime("%Y-%m-%d %H:%M:%S")}', (10, 28), 0, 0.7,
                    (255, 255, 255), 2)
        cv2.putText(bar, f'{progress}  |  {status}', (10, 58), 0, 0.7, (0, 255, 255), 2)
        frame = np.vstack([bar, body])
        size = (frame.shape[1], frame.shape[0])
        if self.writer is None or now - self.segment_start > self.segment_sec or size != self.size:
            self.size = size
            with self.lock:
                self.open_segment(size)
        self.writer.write(frame)
        self.frame_count += 1

    def close(self):
        with self.lock:
            self.close_files()

    def close_files(self):
        if self.writer is not None:
            self.writer.release()
            self.writer = None
        if self.log is not None:
            self.log[0].close()
            self.log = None
