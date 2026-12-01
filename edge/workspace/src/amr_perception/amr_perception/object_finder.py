import os
from collections import deque

import cv2
import numpy as np
import rclpy
from amr_interfaces.msg import DetectedObject
from amr_interfaces.srv import FindObjects
from geometry_msgs.msg import PointStamped, PoseStamped
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from ultralytics import YOLOE
from visualization_msgs.msg import Marker, MarkerArray
import tf2_geometry_msgs  # noqa: F401  PointStampedをBuffer.transformで変換できるよう登録する

from amr_perception.obb import back_project, erode_mask, fit_obb, remove_outliers, remove_plane

# OpenCVのHSVの色相(0〜179)の区間ごとの色名。赤は0付近と179付近にまたがる。
HUE_NAMES = [(5, 'red'), (18, 'orange'), (33, 'yellow'), (80, 'green'), (95, 'cyan'), (130, 'blue'),
             (150, 'purple'), (170, 'pink'), (180, 'red')]
# カメラの色味が青寄りで白や灰色の物も薄く青く写るため、はっきり色の付いた画素だけを色名にする。
MIN_SATURATION = 80


def color_name(bgr_pixels):
    if len(bgr_pixels) == 0:
        return ''
    hsv = cv2.cvtColor(bgr_pixels.reshape(-1, 1, 3), cv2.COLOR_BGR2HSV).reshape(-1, 3)
    h, s, v = hsv[:, 0], hsv[:, 1], hsv[:, 2]
    names = np.full(len(hsv), 'gray', dtype=object)
    names[v < 50] = 'black'
    names[(v >= 50) & (s < MIN_SATURATION) & (v > 180)] = 'white'
    chromatic = (v >= 50) & (s >= MIN_SATURATION)
    lower = 0
    for upper, name in HUE_NAMES:
        names[chromatic & (h >= lower) & (h < upper)] = name
        lower = upper
    values, counts = np.unique(names, return_counts=True)
    return str(values[np.argmax(counts)])


def mask_image(header, mask):
    """真偽値のマスクを、物の画素が255のmono8画像にする。"""
    return Image(header=header, height=mask.shape[0], width=mask.shape[1], encoding='mono8', step=mask.shape[1],
                 data=(mask.astype(np.uint8) * 255).tobytes())


def decode_depth(msg):
    depth = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_UNCHANGED)
    if depth is None:
        return None
    # compressedトランスポートのPNGは16UC1[mm]のまま来る。
    return depth.astype(np.float32) / 1000.0 if depth.dtype == np.uint16 else depth.astype(np.float32)


class ObjectFinder(Node):
    def __init__(self):
        super().__init__('object_finder')
        models_dir = self.declare_parameter('models_dir', '/data/models').value
        # 探す対象を呼び出しごとに文字で変えるため、学習済み語彙固定の-pf無しのモデルを使う。
        # sだと真上から見た積み木などの確信度がしきい値の前後で揺れて見落とすため、mにする。
        model_path = self.declare_parameter('model', 'yoloe-26m-seg.pt').value
        self.conf = self.declare_parameter('conf', 0.25).value
        self.target_frame = self.declare_parameter('target_frame', 'base_link').value
        # 位置は撮った時刻のTFで変換するので古い画像でも正しい。画像が止まったことだけを見分ければよい。
        # 車体とアームを同時に動かすと、ラズパイの負荷で大きく遅れることがある。
        self.max_image_age = self.declare_parameter('max_image_age', 2.0).value
        # target_frameでの床の高さ。
        self.floor_z = self.declare_parameter('floor_z', -0.00945).value
        # 深度で求めた点が床からこの高さ未満なら、物体の段差が深度に出ていないとみなす。
        self.flat_threshold = self.declare_parameter('flat_threshold', 0.01).value
        # そのときは、マスクの重心を通る視線と床からこの高さの水平面との交点を位置にする。
        self.flat_object_height = self.declare_parameter('flat_object_height', 0.015).value
        # 深度の最短距離より近い部分は値が抜け、残った縁や背景の深度で距離と大きさを誤る。マスクのうち深度のある画素が
        # この割合未満なら、深度が無いときと同じく床に置かれた物とみなし、width・heightは出さない。
        self.min_depth_ratio = self.declare_parameter('min_depth_ratio', 0.3).value

        os.makedirs(models_dir, exist_ok=True)
        os.chdir(models_dir)
        self.model = YOLOE(model_path)
        self.classes = None

        self.tf_buffer = Buffer()
        # サービス処理中にTFを待つため、TFの受信は専用ノード(node=None)を別スレッドで回す。
        # selfを渡すとrclpy.spinのexecutorに取られ、処理中はTFが更新されず変換に失敗する。
        self.tf_listener = TransformListener(self.tf_buffer, None, spin_thread=True)

        self.camera_info = None
        # カラーと深度は同じ時刻のフレームを組にする。別々に届き、Wi-Fiが混むと片方が1秒近く遅れることがあるため、
        # その遅れより長い分(毎秒約15枚で約2秒)を両方溜めておく。
        self.colors = deque(maxlen=30)
        self.depths = deque(maxlen=30)
        self.create_subscription(CompressedImage, 'color/image/compressed', self.on_color, qos_profile_sensor_data)
        self.create_subscription(CompressedImage, 'depth/image/compressed', self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, 'color/camera_info', self.on_camera_info, qos_profile_sensor_data)

        self.image_pub = self.create_publisher(Image, '~/image', 1)
        self.marker_pub = self.create_publisher(MarkerArray, '~/markers', 1)
        # 探すたびの候補(OBBを測ったならその箱も)を描いた画像。呼ばれたときにしか出ないため、後から購読しても最後の1枚が届くようにする。
        self.result_image_pub = self.create_publisher(CompressedImage, '~/result_image/compressed',
                                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_service(FindObjects, '~/find', self.on_find)

    def on_color(self, msg):
        self.colors.append(msg)

    def on_depth(self, msg):
        self.depths.append(msg)

    def on_camera_info(self, msg):
        self.camera_info = msg

    def matching_depth(self, stamp):
        target = Time.from_msg(stamp)
        best = min(self.depths, key=lambda d: abs((Time.from_msg(d.header.stamp) - target).nanoseconds), default=None)
        if best is None or abs((Time.from_msg(best.header.stamp) - target).nanoseconds) > 20_000_000:
            return None
        return best

    def on_find(self, request, response):
        queries = [q.strip() for q in request.queries if q.strip()]
        if not queries:
            response.message = 'queries is empty'
            return response
        info = self.camera_info
        if not self.colors or info is None:
            response.message = 'no color image or camera_info received yet'
            return response
        pairs = ((c, self.matching_depth(c.header.stamp)) for c in reversed(list(self.colors)))
        color_msg, depth_msg = next(((c, d) for c, d in pairs if d is not None), (None, None))
        if color_msg is None:
            stamps = lambda msgs: (f'{len(msgs)} from {Time.from_msg(msgs[0].header.stamp).nanoseconds / 1e9:.2f} '  # noqa: E731
                                   f'to {Time.from_msg(msgs[-1].header.stamp).nanoseconds / 1e9:.2f}' if msgs else 'none')
            response.message = (f'no depth image matching the color images (color: {stamps(self.colors)}, '
                                f'depth: {stamps(self.depths)})')
            return response
        age = self.get_clock().now() - Time.from_msg(color_msg.header.stamp)
        if age > Duration(seconds=self.max_image_age):
            response.message = f'latest color image with depth is {age.nanoseconds / 1e9:.1f}s old'
            return response

        frame = cv2.imdecode(np.frombuffer(color_msg.data, np.uint8), cv2.IMREAD_COLOR)
        depth = decode_depth(depth_msg)
        if frame is None or depth is None or depth.shape[:2] != frame.shape[:2]:
            response.message = 'failed to decode images or their sizes differ'
            return response

        # 文字指定の埋め込み計算は重いため、前回と同じ対象なら作り直さない。
        if queries != self.classes:
            self.model.set_classes(queries)
            self.classes = queries
        # 深度と画素単位で重ねるため、マスクを入力画像の解像度で受け取る。
        min_score = request.min_score if request.min_score > 0.0 else self.conf
        result = self.model.predict(frame, conf=min_score, retina_masks=True, verbose=False)[0]

        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        masks = result.masks.data.cpu().numpy().astype(bool) if result.masks is not None else []
        for box, conf, cls, mask in zip(result.boxes.xywh.tolist(), result.boxes.conf.tolist(),
                                        result.boxes.cls.tolist(), masks):
            obj = DetectedObject(label=result.names[int(cls)], score=conf, color=color_name(frame[mask]))
            obj.bbox.center.position.x, obj.bbox.center.position.y = box[0], box[1]
            obj.bbox.size_x, obj.bbox.size_y = box[2], box[3]
            obj.crop_px = float(min(box[2], box[3]))
            if request.want_mask:
                obj.mask = mask_image(color_msg.header, mask)

            valid = mask & (depth > 0) & np.isfinite(depth)
            if valid.any() and valid.sum() >= self.min_depth_ratio * mask.sum():
                vs, us = np.nonzero(valid)
                z = float(np.median(depth[valid]))
                point = PointStamped()
                point.header.stamp = color_msg.header.stamp
                point.header.frame_id = info.header.frame_id
                point.point.x = (float(us.mean()) - cx) * z / fx
                point.point.y = (float(vs.mean()) - cy) * z / fy
                point.point.z = z
                try:
                    obj.position = self.tf_buffer.transform(point, self.target_frame, timeout=Duration(seconds=0.2))
                    obj.position_valid = True
                    obj.width, obj.height = box[2] * z / fx, box[3] * z / fy
                    if obj.position.point.z < self.floor_z + self.flat_threshold:
                        # 深度が小さな物の段差を床とならしてしまうことがあり、そのままだと点が視線に沿って奥・下へずれる。
                        ms, mu = np.nonzero(mask)
                        self.project_to_plane(obj.position, point.header, (mu.mean() - cx) / fx, (ms.mean() - cy) / fy)
                except TransformException as e:
                    self.get_logger().warn(f'cannot transform to {self.target_frame}: {e}')
            elif mask.any():
                # 近すぎる、またはカメラが深度の抜ける状態になると、物の深度がほとんど無いことがある。
                ms, mu = np.nonzero(mask)
                camera = Header(stamp=color_msg.header.stamp, frame_id=info.header.frame_id)
                obj.position.header = Header(stamp=color_msg.header.stamp, frame_id=self.target_frame)
                try:
                    obj.position_valid = self.project_to_plane(obj.position, camera, (mu.mean() - cx) / fx,
                                                               (ms.mean() - cy) / fy)
                except TransformException as e:
                    self.get_logger().warn(f'cannot transform to {self.target_frame}: {e}')
            if request.want_obb and obj.width > 0.0:
                self.fill_obb(obj, mask, depth, (fx, fy, cx, cy), color_msg.header.stamp, info.header.frame_id)
            response.objects.append(obj)

        if request.want_mask:
            response.image = color_msg
        response.success = True
        response.message = f'found {len(response.objects)} object(s)'
        self.publish_debug(color_msg.header, result, response.objects)
        self.publish_result_image(frame, color_msg.header, queries, min_score, response.objects, (fx, fy, cx, cy))
        return response

    def publish_result_image(self, frame, header, queries, min_score, objects, intrinsics):
        fx, fy, cx, cy = intrinsics
        image = frame.copy()
        title = f'{", ".join(queries)}  (min {min_score:.2f}, {len(objects)} found)'
        cv2.rectangle(image, (0, 0), (image.shape[1], 22), (0, 0, 0), -1)
        cv2.putText(image, title, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
        rotation = None
        if any(o.obb_extents.x > 0.0 for o in objects):
            try:
                rotation, origin = self.camera_pose(header.frame_id, header.stamp)
            except TransformException:
                pass
        for obj in objects:
            b = obj.bbox
            x0, y0 = int(b.center.position.x - b.size_x / 2), int(b.center.position.y - b.size_y / 2)
            cv2.rectangle(image, (x0, y0), (int(x0 + b.size_x), int(y0 + b.size_y)), (255, 160, 0), 1)
            has_obb = rotation is not None and obj.obb_extents.x > 0.0
            # 向きが定まらない(上から見て丸い)物は、箱の向きが当てにならないことを色で分ける。
            color = (0, 220, 0) if obj.obb_valid else (0, 200, 255)
            if has_obb:
                p, e = obj.obb_pose.pose, obj.obb_extents
                yaw = 2.0 * np.arctan2(p.orientation.z, p.orientation.w)
                c, s = np.cos(yaw), np.sin(yaw)
                local = np.array([[dx * e.x / 2, dy * e.y / 2, dz * e.z / 2]
                                  for dx in (-1, 1) for dy in (-1, 1) for dz in (-1, 1)])
                corners = local @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + [p.position.x, p.position.y,
                                                                                  p.position.z]
                cam = (corners - origin) @ rotation
                if (cam[:, 2] > 0.01).all():
                    uv = np.stack([cam[:, 0] / cam[:, 2] * fx + cx, cam[:, 1] / cam[:, 2] * fy + cy], 1).astype(int)
                    for i in range(8):
                        for j in range(i + 1, 8):
                            if bin(i ^ j).count('1') == 1:
                                cv2.line(image, tuple(uv[i]), tuple(uv[j]), color, 2, cv2.LINE_AA)
            text = f'{obj.label} {obj.score:.2f}'
            if has_obb:
                text += f' {obj.obb_extents.x * 100:.1f}x{obj.obb_extents.y * 100:.1f}x{obj.obb_extents.z * 100:.1f}cm'
            org = (x0, max(y0 - 6, 36))
            cv2.putText(image, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.putText(image, text, org, cv2.FONT_HERSHEY_SIMPLEX, 0.5, color if has_obb else (255, 200, 120), 1,
                        cv2.LINE_AA)
        ok, jpeg = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            self.result_image_pub.publish(CompressedImage(header=header, format='jpeg', data=jpeg.tobytes()))

    def fill_obb(self, obj, mask, depth, intrinsics, stamp, camera_frame):
        try:
            rotation, origin = self.camera_pose(camera_frame, stamp)
        except TransformException as e:
            self.get_logger().warn(f'cannot transform to {self.target_frame}: {e}')
            return
        points = back_project(erode_mask(mask, obj.crop_px), depth, *intrinsics) @ rotation.T + origin
        points, _ = remove_plane(points, self.floor_z)
        center, yaw, extents, obj.obb_valid = fit_obb(remove_outliers(points), self.floor_z)
        if center is None:
            return
        obj.obb_pose = PoseStamped(header=Header(stamp=stamp, frame_id=self.target_frame))
        p = obj.obb_pose.pose
        p.position.x, p.position.y, p.position.z = (float(v) for v in center)
        p.orientation.z, p.orientation.w = float(np.sin(yaw / 2.0)), float(np.cos(yaw / 2.0))
        obj.obb_extents.x, obj.obb_extents.y, obj.obb_extents.z = (float(v) for v in extents)

    def camera_pose(self, camera_frame, stamp):
        """target_frameから見たカメラの回転行列と位置。"""
        t = self.tf_buffer.lookup_transform(self.target_frame, camera_frame, stamp, timeout=Duration(seconds=0.2))
        q, o = t.transform.rotation, t.transform.translation
        x, y, z, w = q.x, q.y, q.z, q.w
        rotation = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                             [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                             [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        return rotation, np.array([o.x, o.y, o.z])

    def project_to_plane(self, position, camera_header, ray_x, ray_y):
        """カメラから正規化座標(ray_x, ray_y)の向きへ伸ばした視線と、床からflat_object_heightの面との交点へ置き換える。
        視線が床へ向かわず交わらなければ置き換えずFalseを返す。"""
        rotation, o = self.camera_pose(camera_header.frame_id, camera_header.stamp)
        d = rotation @ np.array([ray_x, ray_y, 1.0])
        plane = self.floor_z + self.flat_object_height
        if d[2] >= -1e-6:
            return False
        s = (plane - o[2]) / d[2]
        position.point.x, position.point.y, position.point.z = o[0] + s * d[0], o[1] + s * d[1], plane
        return True

    def publish_debug(self, header, result, objects):
        if self.image_pub.get_subscription_count() > 0:
            annotated = result.plot()
            self.image_pub.publish(Image(header=header, height=annotated.shape[0], width=annotated.shape[1],
                                         encoding='bgr8', step=annotated.shape[1] * 3, data=annotated.tobytes()))
        markers = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
        for i, obj in enumerate(o for o in objects if o.position_valid):
            # rclpyのメッセージ代入はコピーされないため、値をコピーして返却値の位置を書き換えないようにする。
            p = obj.position.point
            sphere = Marker(header=obj.position.header, ns='objects', id=i, type=Marker.SPHERE, action=Marker.ADD)
            sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = p.x, p.y, p.z
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.03
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = 0.8, 0.2, 1.0, 1.0
            # RVizは空白の幅を文字の大きさに合わせて縮めず単語が大きく離れて表示されるため、空白を使わない。
            text = f'{obj.label}/{obj.color}/{obj.score:.2f}'.replace(' ', '_')
            label = Marker(header=obj.position.header, ns='labels', id=i, type=Marker.TEXT_VIEW_FACING,
                           action=Marker.ADD, text=text)
            label.pose.position.x, label.pose.position.y, label.pose.position.z = p.x, p.y, p.z + 0.05
            label.pose.orientation.w = 1.0
            label.scale.z = 0.03
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            markers.markers += [sphere, label]
        self.marker_pub.publish(markers)


def main():
    rclpy.init()
    node = ObjectFinder()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
