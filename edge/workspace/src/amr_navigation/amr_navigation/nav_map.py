"""地図・進入禁止の長方形・行き先をまとめて扱い、スマホのアプリとNav2へ渡すノード。

mode=mappingではslam_toolboxの/mapを壁の向きにそろえて~/mapへ出し、見回し・保存を受け付ける。
mode=navigationでは保存した地図をそろえた向きで/mapへ出し、禁止マスクとAMCLの初期位置を出す。
壁に貼ったAprilTag(tag36h11)が頭部カメラに映れば、その地図上の位置を保存し、走る時はそこから自分の位置を決める。
"""
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Pose2D, PoseStamped, PoseWithCovarianceStamped, Twist, Vector3
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan
from slam_toolbox.srv import DeserializePoseGraph, Reset, SerializePoseGraph
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.duration import Duration
from rclpy.time import Time
from std_msgs.msg import Float64, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
UNKNOWN = -1


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def rot(theta):
    c, s = math.cos(theta), math.sin(theta)
    return np.array([[c, -s], [s, c]])


def wall_angle(grid, resolution, origin, step=math.radians(0.5)):
    """占有セルの並ぶ向きが縦横にそろう回転角[rad](-45〜45°)。占有セルを回して縦・横に投影し、
    壁が1つの列・行に集まるほど投影が尖ることを使う。壁が少なければ0。"""
    ys, xs = np.nonzero(grid >= 65)
    if len(xs) < 30:
        return 0.0
    pts = np.stack([origin[0] + (xs + 0.5) * resolution, origin[1] + (ys + 0.5) * resolution], axis=1)
    pts = pts[np.random.default_rng(0).permutation(len(pts))[:20000]]

    def score(theta):
        p = pts @ rot(-theta).T
        total = 0.0
        for axis in (0, 1):
            counts = np.bincount(np.floor((p[:, axis] - p[:, axis].min()) / 0.05).astype(int))
            total += float((counts.astype(float) ** 2).sum())
        return total

    coarse = np.arange(-math.pi / 4, math.pi / 4, step)
    best = max(coarse, key=score)
    fine = np.arange(best - step, best + step, math.radians(0.1))
    return float(max(fine, key=score))


def match_scan(grid, resolution, origin, points, candidates, yaws, sigma=0.05):
    """車体から見たスキャンの点(N×2)を、候補の位置(M×2)・向きに置いたとき、地図の壁と一番重なる(x, y, yaw, 点の割合)。
    重なりは、点から一番近い壁までの距離をガウスにした平均。"""
    dist = cv2.distanceTransform((grid < 65).astype(np.uint8), cv2.DIST_L2, 5) * resolution
    h, w = grid.shape
    best = (-1.0, 0.0, 0.0, 0.0)
    for yaw in yaws:
        p = points @ rot(yaw).T
        world = candidates[:, None, :] + p[None, :, :]
        cols = np.floor((world[..., 0] - origin[0]) / resolution).astype(int)
        rows = np.floor((world[..., 1] - origin[1]) / resolution).astype(int)
        inside = (cols >= 0) & (cols < w) & (rows >= 0) & (rows < h)
        d = np.where(inside, dist[rows.clip(0, h - 1), cols.clip(0, w - 1)], 1.0)
        score = np.exp(-(d ** 2) / (2 * sigma ** 2)).mean(axis=1)
        i = int(score.argmax())
        if score[i] > best[0]:
            best = (float(score[i]), float(candidates[i, 0]), float(candidates[i, 1]), float(yaw))
    return best[1], best[2], best[3], best[0]


def compose(a, b):
    """2次元の姿勢(x, y, yaw)の合成a∘b。"""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def angle_diff(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


def tag_pose_2d(rvec, tvec, cam_to_base):
    """カメラ座標のタグの姿勢を、base_frameから見た床の上の(x, y, yaw)にする。yawはタグの面から手前へ出る向き。"""
    r, _ = cv2.Rodrigues(rvec)
    cam_r, cam_t = cam_to_base
    center = cam_r @ tvec.reshape(3) + cam_t
    normal = cam_r @ r[:, 2]
    return float(center[0]), float(center[1]), math.atan2(normal[1], normal[0])


def solve_tag(square, corners, k, d, max_error=2.0):
    """タグの4隅からカメラ座標の(rvec, tvec)。面がカメラを向き、写し直した隅のずれがmax_error[px]以内の時だけ返す。"""
    # このOpenCVのSOLVEPNP_IPPE_SQUAREは斜めのタグで大きく外れるため、ITERATIVEを使う。
    ok, rvec, tvec = cv2.solvePnP(square, corners, k, d, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    projected, _ = cv2.projectPoints(square, rvec, tvec, k, d)
    if np.max(np.linalg.norm(projected.reshape(4, 2) - corners, axis=1)) > max_error:
        return None
    if cv2.Rodrigues(rvec)[0][2, 2] >= 0:
        return None
    return rvec, tvec


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def rotate_grid(grid, resolution, origin, theta):
    """世界座標で-thetaだけ回した地図の(格子, 原点)。thetaだけ傾いた壁が縦横にそろう。"""
    h, w = grid.shape
    corners = np.array([[0, 0], [w, 0], [0, h], [w, h]], dtype=float) * resolution + origin
    turned = corners @ rot(-theta).T
    lo, hi = turned.min(axis=0), turned.max(axis=0)
    size = np.ceil((hi - lo) / resolution).astype(int)
    # 回した地図の画素(中心が整数)から元の地図の画素への写像。
    m = rot(theta)
    t = (m @ (lo + 0.5 * resolution) - origin) / resolution - 0.5
    affine = np.hstack([m, t[:, None]])
    src = grid.astype(np.int16) + 1
    out = cv2.warpAffine(src, affine, (int(size[0]), int(size[1])), flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP,
                         borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    return (out - 1).astype(np.int8), lo


class NavMap(Node):
    def __init__(self):
        super().__init__('nav_map')
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.mode = p('mode', 'navigation')
        self.dir = os.path.join(p('maps_dir', '/data/nav/maps'), p('map_name', 'home'))
        self.map_frame = p('map_frame', 'map')
        self.base_frame = p('base_frame', 'base_footprint')
        self.turn_speed = p('turn_speed', 0.4)
        self.pose_period = p('pose_period', 0.2)
        # 印刷したタグの黒い四角の一辺[m]。
        self.tag_size = p('tag_size', 0.15)
        self.tag_period = p('tag_period', 0.5)
        self.tag_max_distance = p('tag_max_distance', 3.0)
        self.tag_wait = p('tag_wait', 8.0)
        # 止まっている時、タグから出した位置と今の位置がこれ以上ずれていたら、運ばれたとみなして位置を直す。
        self.relocalize_distance = p('relocalize_distance', 0.3)
        self.relocalize_angle = math.radians(p('relocalize_angle_deg', 15.0))
        self.saved_tags = {}
        self.restoring = False
        self.seen_tags = {}
        self.tag_log = {}
        self.cam_info = None
        self.last_tag_time = 0.0
        self.moving_since = time.time()
        self.started = time.time()
        self.raw = None
        self.auto_angle = 0.0
        self.manual_angle = 0.0
        self.aligned = None
        self.zones = {'zones': [], 'goals': []}
        self.last_pose = None
        self.yaw = None
        self.turning = False
        self.lock = threading.Lock()
        group = ReentrantCallbackGroup()

        self.tf_buffer = Buffer()
        TransformListener(self.tf_buffer, self)
        self.map_pub = self.create_publisher(OccupancyGrid, '~/map', LATCHED)
        self.zones_pub = self.create_publisher(String, '~/zones', LATCHED)
        self.pose_pub = self.create_publisher(PoseStamped, '~/robot_pose', 10)
        self.tags_pub = self.create_publisher(String, '~/tags', LATCHED)
        self.notice_pub = self.create_publisher(String, '~/notice', 10)
        self.angle_pub = self.create_publisher(Float64, '~/angle', LATCHED)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(String, '~/zones_set', self.on_zones_set, 10)
        self.create_subscription(Float64, '~/manual_angle_set', self.on_manual_angle, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 10, callback_group=group)
        self.create_service(Trigger, '~/reset_angle', self.on_reset_angle)
        self.create_timer(self.pose_period, self.publish_pose)
        self.create_timer(2.0, self.publish_tags)
        self.scan = None
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, p('tag_info_topic', '/head_camera/color/camera_info'),
                                 lambda m: setattr(self, 'cam_info', m), 1)
        self.create_subscription(CompressedImage, p('tag_image_topic', '/head_camera/color/image_raw/compressed'),
                                 self.on_image, qos_profile_sensor_data, callback_group=group)
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        self.aruco_params = cv2.aruco.DetectorParameters_create()

        if self.mode == 'mapping':
            self.create_subscription(OccupancyGrid, '/map', self.on_slam_map, LATCHED)
            self.create_service(Trigger, '~/look_around', self.on_look_around, callback_group=group)
            self.create_service(Trigger, '~/save', self.on_save, callback_group=group)
            self.create_service(Trigger, '~/rewind_map', self.on_rewind_map, callback_group=group)
            self.create_service(Trigger, '~/align_to_tag', self.on_align_to_tag)
            self.create_service(Trigger, '~/clear_map', self.on_clear_map, callback_group=group)
            self.reset_client = self.create_client(Reset, '/slam_toolbox/reset', callback_group=group)
            self.serialize_client = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map',
                                                       callback_group=group)
            self.deserialize_client = self.create_client(DeserializePoseGraph, '/slam_toolbox/deserialize_map',
                                                         callback_group=group)
            self.load_zones()
            self.zones_pub.publish(String(data=json.dumps(self.zones, ensure_ascii=False)))
            self.restoring = True
            threading.Thread(target=self.continue_map, daemon=True).start()
            self.create_timer(1.0, self.rewind_if_carried, callback_group=group)
        else:
            self.nav_map_pub = self.create_publisher(OccupancyGrid, '/map', LATCHED)
            self.mask_pub = self.create_publisher(OccupancyGrid, '/keepout_filter_mask', LATCHED)
            self.info_pub = self.create_publisher(CostmapFilterInfo, '/costmap_filter_info', LATCHED)
            self.initial_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
            self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_amcl_pose, 10)
            self.create_service(Trigger, '~/localize', self.on_localize, callback_group=group)
            self.localized = False
            self.sent_initial = False
            self.load()
            self.create_timer(1.0, self.send_initial_pose)
            self.create_timer(2.0, self.save_pose)
            self.create_timer(1.0, self.relocalize_if_carried, callback_group=group)

    # --- 地図 ---

    def on_slam_map(self, msg):
        grid = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        o = msg.info.origin.position
        with self.lock:
            self.raw = (grid, msg.info.resolution, np.array([o.x, o.y]))
            self.auto_angle = wall_angle(*self.raw)
            self.publish_aligned()

    def angle(self):
        return self.auto_angle + self.manual_angle

    def publish_aligned(self):
        grid, resolution, origin = self.raw
        out, lo = rotate_grid(grid, resolution, origin, self.angle())
        self.aligned = (out, resolution, lo)
        msg = self.grid_msg(out, resolution, lo)
        self.map_pub.publish(msg)
        if self.mode != 'mapping':
            self.nav_map_pub.publish(msg)
            self.publish_mask()
        self.angle_pub.publish(Float64(data=math.degrees(self.angle())))

    def grid_msg(self, grid, resolution, origin):
        msg = OccupancyGrid()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.info.resolution = float(resolution)
        msg.info.height, msg.info.width = grid.shape
        msg.info.origin.position.x, msg.info.origin.position.y = float(origin[0]), float(origin[1])
        msg.info.origin.orientation.w = 1.0
        msg.data = grid.flatten().tolist()
        return msg

    def on_manual_angle(self, msg):
        with self.lock:
            if self.raw is None:
                return
            before = self.angle()
            self.manual_angle = math.radians(msg.data) - self.auto_angle
            self.turn_zones(self.angle() - before)
            self.publish_aligned()
            self.keep_meta()

    def on_align_to_tag(self, _, response):
        """タグを貼った壁が地図の上に来るよう、壁にそろえた向きのまま90°単位で回す。"""
        tags = {**self.saved_tags, **self.median_tags()}
        with self.lock:
            if self.raw is None or not tags:
                response.success = False
                response.message = 'no map yet' if self.raw is None else 'no AprilTag seen yet'
                return response
            # タグの表(部屋の側)が地図の下(-y)を向く角度に一番近い、壁にそろえた角度。
            tag_id = min(tags)
            quarter = round((tags[tag_id][2] + math.pi / 2 - self.auto_angle) / (math.pi / 2)) % 4
            before = self.angle()
            self.manual_angle = math.radians(90 * (quarter if quarter < 3 else -1))
            self.turn_zones(self.angle() - before)
            self.publish_aligned()
            self.keep_meta()
        response.success, response.message = True, f'AprilTag {tag_id} is now at the top'
        return response

    def turn_zones(self, delta):
        """地図を90°単位で回した時に、長方形と行き先も一緒に回す(それ以外の小さな回転では動かさない)。"""
        quarter = round(delta / (math.pi / 2))
        if quarter == 0:
            return
        r = rot(-quarter * math.pi / 2)
        for z in self.zones['zones']:
            (z['x0'], z['y0']), (z['x1'], z['y1']) = (r @ [z['x0'], z['y0']]).tolist(), (r @ [z['x1'], z['y1']]).tolist()
        for g in self.zones['goals']:
            (g['x'], g['y']) = (r @ [g['x'], g['y']]).tolist()
            g['yaw'] = angle_diff(g['yaw'] - quarter * math.pi / 2, 0.0)
        if self.mode != 'mapping':
            self.write_zones()
        self.zones_pub.publish(String(data=json.dumps(self.zones, ensure_ascii=False)))

    def on_reset_angle(self, _, response):
        with self.lock:
            if self.raw is None:
                response.success, response.message = False, 'no map yet'
                return response
            before = self.angle()
            self.manual_angle = 0.0
            self.turn_zones(self.angle() - before)
            self.publish_aligned()
            self.keep_meta()
        response.success, response.message = True, f'angle reset to {math.degrees(self.auto_angle):.1f} deg'
        return response

    # --- ロボットの位置 ---

    def robot_pose(self, raw_frame=False):
        """そろえた地図でのロボットの(x, y, yaw)。地図作りの間はslam_toolboxの地図からangleだけ回す(raw_frameなら回さない)。"""
        try:
            t = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, Time()).transform
        except TransformException:
            return None
        xy, yaw = np.array([t.translation.x, t.translation.y]), yaw_of(t.rotation)
        if self.mode == 'mapping' and not raw_frame:
            xy, yaw = rot(-self.angle()) @ xy, yaw - self.angle()
        return float(xy[0]), float(xy[1]), yaw

    def publish_pose(self):
        pose = self.robot_pose()
        if pose is None:
            return
        self.last_pose = pose
        msg = PoseStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = pose[0], pose[1]
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(pose[2] / 2), math.cos(pose[2] / 2)
        self.pose_pub.publish(msg)

    # --- 見回し ---

    def on_odom(self, msg):
        self.yaw = yaw_of(msg.pose.pose.orientation)
        v = msg.twist.twist
        if abs(v.linear.x) > 0.01 or abs(v.angular.z) > 0.02:
            self.moving_since = time.time()

    def turn(self, angle):
        """odomの向きでangleだけその場で回る。"""
        done, last = 0.0, self.yaw
        deadline = time.time() + abs(angle) / self.turn_speed * 2.5 + 5.0
        while abs(done) < abs(angle) and time.time() < deadline and rclpy.ok():
            time.sleep(0.05)
            now = self.yaw
            done += math.atan2(math.sin(now - last), math.cos(now - last))
            last = now
            remaining = abs(angle) - abs(done)
            speed = min(self.turn_speed, max(0.15, 1.5 * remaining))
            self.cmd_pub.publish(Twist(angular=Vector3(z=math.copysign(speed, angle))))
        self.cmd_pub.publish(Twist())
        return abs(done) >= abs(angle) - 0.05

    def on_look_around(self, _, response):
        if self.yaw is None or self.turning:
            response.success = False
            response.message = 'no odometry' if self.yaw is None else 'already turning'
            return response
        self.turning = True
        try:
            # 回った分を戻し、電源やケーブルを巻き込まないようにする。
            ok = self.turn(2 * math.pi) and self.turn(-2 * math.pi)
        finally:
            self.turning = False
        response.success, response.message = ok, 'looked around' if ok else 'turning timed out'
        return response

    # --- 保存・読み込み ---

    def on_save(self, _, response):
        with self.lock:
            if self.raw is None:
                response.success, response.message = False, 'no map from slam_toolbox yet'
                return response
            os.makedirs(self.dir, exist_ok=True)
            grid, resolution, origin = self.raw
            np.savez_compressed(os.path.join(self.dir, 'raw.npz'), grid=grid, resolution=resolution, origin=origin)
            self.update_saved_tags()
            self.write_meta()
            # 地図作りの間に90°回した長方形と行き先は、地図と一緒に保存する。
            self.write_zones()
        # 次に同じ名前で地図を作る時に続きから始められるよう、slam_toolboxの中身(ポーズグラフ)も保存する。
        future = self.serialize_client.call_async(SerializePoseGraph.Request(filename=self.posegraph()))
        done = self.wait(future, 30.0)
        if done is None or done.result != 0:
            response.success = False
            response.message = f'saved the map to {self.dir}, but slam_toolbox did not save its pose graph'
            return response
        tags = ', '.join(str(i) for i in sorted(self.saved_tags)) or 'none'
        response.success, response.message = True, f'saved to {self.dir} (AprilTags: {tags})'
        return response

    def posegraph(self):
        return os.path.join(self.dir, 'slam')

    @staticmethod
    def wait(future, timeout):
        event = threading.Event()
        future.add_done_callback(lambda _: event.set())
        return future.result() if event.wait(timeout) else None

    def keep_meta(self):
        """地図作りの間の角度は、保存した地図とは別の地図のものなので、保存するまで書かない。"""
        if self.mode != 'mapping':
            self.write_meta()

    def load_zones(self):
        path = os.path.join(self.dir, 'zones.json')
        if os.path.exists(path):
            with open(path) as f:
                self.zones = json.load(f)

    def write_meta(self):
        if not os.path.isdir(self.dir):
            return
        meta = {'auto_angle_deg': math.degrees(self.auto_angle), 'manual_angle_deg': math.degrees(self.manual_angle),
                'last_pose': self.last_pose, 'tags': {str(k): list(v) for k, v in self.saved_tags.items()}}
        self.write_json('meta.json', meta)

    def write_json(self, name, data):
        path = os.path.join(self.dir, name)
        with open(path + '.tmp', 'w') as f:
            json.dump(data, f, ensure_ascii=False, indent=1)
        os.replace(path + '.tmp', path)

    def load(self):
        path = os.path.join(self.dir, 'raw.npz')
        if not os.path.exists(path):
            self.get_logger().error(f'no saved map at {path}; make the map first')
            return
        d = np.load(path)
        meta = self.read_meta()
        with self.lock:
            self.raw = (d['grid'], float(d['resolution']), d['origin'])
            self.auto_angle = math.radians(meta['auto_angle_deg'])
            self.manual_angle = math.radians(meta['manual_angle_deg'])
            self.last_pose = meta.get('last_pose')
            self.load_zones()
            self.publish_aligned()
        self.zones_pub.publish(String(data=json.dumps(self.zones, ensure_ascii=False)))
        self.get_logger().info(f'loaded {self.dir}: {len(self.zones["zones"])} keep-out zone(s), '
                               f'{len(self.zones["goals"])} goal(s), {len(self.saved_tags)} AprilTag(s), '
                               f'angle {math.degrees(self.angle()):.1f} deg')

    def read_meta(self):
        with open(os.path.join(self.dir, 'meta.json')) as f:
            meta = json.load(f)
        self.saved_tags = {int(k): tuple(v) for k, v in meta.get('tags', {}).items()}
        return meta

    def save_pose(self):
        if self.localized and self.last_pose is not None:
            with self.lock:
                self.write_meta()

    # --- 進入禁止・行き先 ---

    def on_zones_set(self, msg):
        try:
            data = json.loads(msg.data)
            zones = [{k: float(z[k]) for k in ('x0', 'y0', 'x1', 'y1')} | {'id': str(z.get('id', i))}
                     for i, z in enumerate(data.get('zones', []))]
            goals = [{'name': str(g['name']), 'x': float(g['x']), 'y': float(g['y']), 'yaw': float(g.get('yaw', 0.0))}
                     for g in data.get('goals', [])]
        except (ValueError, KeyError, TypeError, AttributeError) as e:
            self.get_logger().warn(f'ignoring malformed zones: {e}')
            return
        with self.lock:
            self.zones = {'zones': zones, 'goals': goals}
            if os.path.isdir(self.dir):
                self.write_zones()
            if self.mode != 'mapping' and self.aligned is not None:
                self.publish_mask()
        self.zones_pub.publish(String(data=json.dumps(self.zones, ensure_ascii=False)))

    def write_zones(self):
        self.write_json('zones.json', self.zones)

    def publish_mask(self):
        """長方形の中を100(通れない)、外を0にした、地図と同じ格子の禁止マスク。"""
        grid, resolution, origin = self.aligned
        mask = np.zeros(grid.shape, dtype=np.int8)
        h, w = grid.shape
        for z in self.zones['zones']:
            c0 = int(np.clip(math.floor((min(z['x0'], z['x1']) - origin[0]) / resolution), 0, w))
            c1 = int(np.clip(math.ceil((max(z['x0'], z['x1']) - origin[0]) / resolution), 0, w))
            r0 = int(np.clip(math.floor((min(z['y0'], z['y1']) - origin[1]) / resolution), 0, h))
            r1 = int(np.clip(math.ceil((max(z['y0'], z['y1']) - origin[1]) / resolution), 0, h))
            mask[r0:r1, c0:c1] = 100
        self.mask_pub.publish(self.grid_msg(mask, resolution, origin))
        info = CostmapFilterInfo(type=0, filter_mask_topic='/keepout_filter_mask', base=0.0, multiplier=1.0)
        info.header.frame_id = self.map_frame
        self.info_pub.publish(info)

    # --- AMCLの初期位置 ---

    def on_amcl_pose(self, _):
        self.localized = True

    def on_scan(self, msg):
        self.scan = msg

    def scan_points(self):
        """今のスキャンの点を、base_frameから見た(x, y)で最大180点。"""
        s = self.scan
        if s is None:
            return None
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, s.header.frame_id, Time()).transform
        except TransformException:
            return None
        r = np.array(s.ranges)
        a = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > s.range_min) & (r < s.range_max)
        pts = np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], axis=1)
        pts = pts @ rot(yaw_of(t.rotation)).T + [t.translation.x, t.translation.y]
        return pts[np.linspace(0, len(pts) - 1, min(len(pts), 180)).astype(int)] if len(pts) else None

    def localize(self, layers=None, seed=None):
        """スキャンが壁に一番重なる所を探す。seed(タグから出した位置)があればその近くだけ、無ければ地図の空いている所と
        向きを全部試してから近くを細かく詰める。"""
        points = self.scan_points()
        layers = layers or self.aligned
        if points is None or layers is None:
            return None
        grid, resolution, origin = layers
        if seed is None:
            rows, cols = np.nonzero(grid == 0)
            keep = (rows % 2 == 0) & (cols % 2 == 0)
            candidates = np.stack([origin[0] + (cols[keep] + 0.5) * resolution,
                                   origin[1] + (rows[keep] + 0.5) * resolution], axis=1)
            x, y, yaw, _ = match_scan(grid, resolution, origin, points, candidates, np.radians(np.arange(0, 360, 2)))
            reach, turn = 0.1, 3
        else:
            (x, y, yaw), reach, turn = seed, 0.2, 6
        steps = np.arange(-reach, reach + 0.001, 0.02)
        dx, dy = np.meshgrid(steps, steps)
        near = np.stack([x + dx.ravel(), y + dy.ravel()], axis=1)
        return match_scan(grid, resolution, origin, points, near, yaw + np.radians(np.arange(-turn, turn + 0.01, 0.5)))

    def find_pose(self, layers=None, raw_frame=False):
        """見えているタグがあればそこから、無ければスキャンだけで(x, y, yaw, 重なり, 'tag'|'scan')を返す。"""
        seed = self.pose_from_tag(raw_frame)
        found = self.localize(layers, seed)
        return None if found is None else (*found, 'tag' if seed else 'scan')

    def on_localize(self, _, response):
        found = self.find_pose()
        if found is None:
            response.success, response.message = False, 'no scan or no map'
            return response
        x, y, yaw, score, source = found
        self.last_pose = (x, y, yaw)
        self.publish_initial(x, y, yaw)
        self.notice('localized', source)
        response.success = True
        response.message = f'at ({x:.2f}, {y:.2f}) facing {math.degrees(yaw):.0f} deg, match {score:.2f}, by {source}'
        self.get_logger().info(f'localized {response.message}')
        return response

    def send_initial_pose(self):
        if self.localized:
            return
        # AMCLは初期位置を受けるとmap→odomを出し始める(/amcl_poseは動くまで出さない)。
        if self.sent_initial and self.tf_buffer.can_transform(self.map_frame, self.base_frame, Time()):
            self.localized = True
            return
        if not self.sent_initial:
            # 地図にタグがあれば、映るまで少し待つ(スキャンだけより確か)。
            if self.saved_tags and self.pose_from_tag() is None and time.time() - self.started < self.tag_wait:
                return
            found = self.find_pose()
            if found is None:
                return
            self.last_pose = found[:3]
            self.get_logger().info(f'localized at ({found[0]:.2f}, {found[1]:.2f}) facing '
                                   f'{math.degrees(found[2]):.0f} deg, match {found[3]:.2f}, by {found[4]}')
            self.notice('localized', found[4])
        self.sent_initial = True
        self.publish_initial(*self.last_pose)

    def publish_initial(self, x, y, yaw):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = float(x), float(y)
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.1 ** 2
        msg.pose.covariance[35] = math.radians(10) ** 2
        self.initial_pub.publish(msg)

    # --- AprilTag ---

    def on_image(self, msg):
        now = time.time()
        if self.cam_info is None or now - self.last_tag_time < self.tag_period:
            return
        self.last_tag_time = now
        image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
        if image is None:
            return
        corners, ids, _ = cv2.aruco.detectMarkers(image, self.aruco_dict, parameters=self.aruco_params)
        if ids is None:
            return
        stamp = Time.from_msg(msg.header.stamp)
        try:
            t = self.tf_buffer.lookup_transform(self.base_frame, msg.header.frame_id, stamp,
                                                timeout=Duration(seconds=0.2)).transform
        except TransformException:
            return
        cam_to_base = (quat_matrix(t.rotation), np.array([t.translation.x, t.translation.y, t.translation.z]))
        try:
            m = self.tf_buffer.lookup_transform(self.map_frame, self.base_frame, stamp).transform
            base_in_map = (m.translation.x, m.translation.y, yaw_of(m.rotation))
        except TransformException:
            base_in_map = None
        k = np.array(self.cam_info.k).reshape(3, 3)
        d = np.array(self.cam_info.d)
        s = self.tag_size / 2
        square = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]], dtype=np.float64)
        for c, tag_id in zip(corners, ids.ravel()):
            found = solve_tag(square, c.reshape(4, 2).astype(np.float64), k, d)
            if found is None or np.linalg.norm(found[1]) > self.tag_max_distance:
                continue
            rvec, tvec = found
            in_base = tag_pose_2d(rvec, tvec, cam_to_base)
            self.seen_tags[int(tag_id)] = (now, in_base)
            if self.mode == 'mapping' and base_in_map is not None and not self.restoring:
                tag = compose(base_in_map, in_base)
                # 運ばれて地図がずれている間の見え方で、保存したタグの位置を書き換えない。
                if self.far(tag, self.saved_tags.get(int(tag_id))):
                    continue
                log = self.tag_log.setdefault(int(tag_id), [])
                log.append(tag)
                del log[:-50]

    def publish_tags(self):
        """地図にあるタグと、地図作りの間に見たタグの位置(そろえた地図の座標)。向きをそろえ直すことがあるため毎回作る。"""
        tags = []
        for tag_id, (x, y, yaw) in sorted({**self.saved_tags, **self.median_tags()}.items()):
            (x, y), yaw = rot(-self.angle()) @ np.array([x, y]), yaw - self.angle()
            tags.append({'id': tag_id, 'x': float(x), 'y': float(y), 'yaw': float(yaw)})
        self.tags_pub.publish(String(data=json.dumps(tags)))

    def notice(self, kind, source):
        self.notice_pub.publish(String(data=json.dumps({'kind': kind, 'by': source})))

    def median_tags(self):
        """地図作りの間に見たタグの位置(slam_toolboxの地図の座標)の中央値。"""
        tags = {}
        for tag_id, log in list(self.tag_log.items()):
            a = np.array(log)
            yaw = math.atan2(np.median(np.sin(a[:, 2])), np.median(np.cos(a[:, 2])))
            tags[tag_id] = (float(np.median(a[:, 0])), float(np.median(a[:, 1])), yaw)
        return tags

    def update_saved_tags(self):
        self.saved_tags.update(self.median_tags())

    def pose_from_tag(self, raw_frame=False, max_age=2.0):
        """最近見えた、地図にあるタグから出したロボットの位置。raw_frameならslam_toolboxの地図の座標、でなければ
        そろえた地図の座標。"""
        now = time.time()
        for tag_id, (seen, in_base) in sorted(self.seen_tags.items(), key=lambda kv: -kv[1][0]):
            if now - seen > max_age or tag_id not in self.saved_tags:
                continue
            x, y, yaw = self.saved_tags[tag_id]
            if not raw_frame:
                (x, y), yaw = rot(-self.angle()) @ np.array([x, y]), yaw - self.angle()
            return compose((float(x), float(y), yaw), inverse(in_base))
        return None

    def far(self, a, b):
        return b is not None and (math.hypot(a[0] - b[0], a[1] - b[1]) >= self.relocalize_distance or
                                  abs(angle_diff(a[2], b[2])) >= self.relocalize_angle)

    def relocalize_if_carried(self):
        """止まっている時に、タグから出した位置と今の位置が大きくずれていれば(手で運ばれた等)、位置を直す。"""
        if not self.localized or time.time() - self.moving_since < 2.0:
            return
        tag = self.pose_from_tag(max_age=1.0)
        now = self.robot_pose()
        if tag is None or now is None:
            return
        if not self.far(tag, now):
            return
        found = self.localize(seed=tag)
        if found is None:
            return
        x, y, yaw, score = found
        self.get_logger().warn(f'AprilTag says ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f} deg) but AMCL says '
                               f'({now[0]:.2f}, {now[1]:.2f}, {math.degrees(now[2]):.0f} deg); relocalizing '
                               f'(match {score:.2f})')
        self.last_pose = (x, y, yaw)
        self.publish_initial(x, y, yaw)
        self.notice('relocalized', 'tag')
        self.moving_since = time.time()

    def continue_map(self):
        """前に保存した地図の続きから作る。"""
        try:
            if not os.path.exists(self.posegraph() + '.posegraph'):
                return
            self.read_meta()
            if not self.deserialize_client.wait_for_service(timeout_sec=30.0):
                self.get_logger().error('slam_toolbox is not up; starting a new map instead of continuing')
                return
            for _ in range(int(self.tag_wait / 0.5)):
                time.sleep(0.5)
                if not self.saved_tags or self.pose_from_tag(raw_frame=True) is not None:
                    break
            if self.load_saved_map('continuing'):
                self.notice('continued', self.last_source)
        finally:
            self.restoring = False

    def rewind_if_carried(self):
        """地図作りの間に、止まっている時のタグから出した位置とslam_toolboxの位置が大きくずれていれば(手で運ばれた、
        電源を入れ直した等)、ずれた後の地図は使えないので、最後に保存した地図をタグの位置から読み込み直す。"""
        if self.restoring or time.time() - self.moving_since < 2.0 or \
                not os.path.exists(self.posegraph() + '.posegraph'):
            return
        tag = self.pose_from_tag(raw_frame=True, max_age=1.0)
        now = self.robot_pose(raw_frame=True)
        if tag is None or now is None or not self.far(tag, now):
            return
        self.restoring = True
        try:
            self.get_logger().warn(f'AprilTag says ({tag[0]:.2f}, {tag[1]:.2f}, {math.degrees(tag[2]):.0f} deg) but '
                                   f'slam_toolbox says ({now[0]:.2f}, {now[1]:.2f}, {math.degrees(now[2]):.0f} deg); '
                                   f'going back to the last saved map')
            self.tag_log.clear()
            if self.load_saved_map('rewound to'):
                self.notice('rewound', self.last_source)
        finally:
            self.moving_since = time.time()
            self.restoring = False

    def on_rewind_map(self, _, response):
        if self.restoring or not os.path.exists(self.posegraph() + '.posegraph'):
            response.success = False
            response.message = 'busy' if self.restoring else 'no saved map to go back to'
            return response
        self.restoring = True
        try:
            self.tag_log.clear()
            response.success = self.load_saved_map('rewound to')
            response.message = f'back to the saved map, placed by {self.last_source}' if response.success else \
                'could not load the saved map'
        finally:
            self.moving_since = time.time()
            self.restoring = False
        return response

    def on_clear_map(self, _, response):
        """地図を空にして今の所から作り直す。保存した地図は、次に保存するまで残す。"""
        if self.restoring:
            response.success, response.message = False, 'busy'
            return response
        self.restoring = True
        try:
            if self.wait(self.reset_client.call_async(Reset.Request()), 10.0) is None:
                response.success, response.message = False, 'slam_toolbox did not reset'
                return response
            # 保存したタグは前の地図の座標なので、残すと新しい地図を前の地図へ戻してしまう。
            self.saved_tags = {}
            self.tag_log.clear()
            self.manual_angle = 0.0
            response.success, response.message = True, 'cleared; mapping from here'
        finally:
            self.moving_since = time.time()
            self.restoring = False
        return response

    def load_saved_map(self, verb):
        """保存したポーズグラフを、前の地図の上での今の位置(タグ、無ければスキャン)からslam_toolboxに読み込ませる。"""
        meta = self.read_meta()
        self.manual_angle = math.radians(meta.get('manual_angle_deg', 0.0))
        self.load_zones()
        self.zones_pub.publish(String(data=json.dumps(self.zones, ensure_ascii=False)))
        d = np.load(os.path.join(self.dir, 'raw.npz'))
        found = self.find_pose((d['grid'], float(d['resolution']), d['origin']), raw_frame=True)
        if found is None:
            self.get_logger().error('no scan; cannot place the robot on the saved map')
            return False
        x, y, yaw, score, source = found
        req = DeserializePoseGraph.Request(filename=self.posegraph(), match_type=DeserializePoseGraph.Request.START_AT_GIVEN_POSE,
                                           initial_pose=Pose2D(x=float(x), y=float(y), theta=float(yaw)))
        if self.wait(self.deserialize_client.call_async(req), 60.0) is None:
            self.get_logger().error('slam_toolbox did not load the saved map')
            return False
        self.last_source = source
        self.get_logger().info(f'{verb} {self.dir} from ({x:.2f}, {y:.2f}) facing {math.degrees(yaw):.0f} deg, '
                               f'match {score:.2f}, by {source}')
        return True


def main():
    rclpy.init()
    node = NavMap()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
