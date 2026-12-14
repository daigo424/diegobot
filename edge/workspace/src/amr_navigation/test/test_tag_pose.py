import math

import cv2
import numpy as np

from amr_navigation.nav_map import compose, inverse, solve_tag, tag_pose_2d

# 光学座標(x右・y下・z前)からbase(x前・y左・z上)への回転。
OPTICAL_TO_BASE = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
K = np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1]])
SIZE = 0.15


def marker_image(tag_id, pixels=200):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    inner = draw(d, tag_id, pixels)
    return cv2.copyMakeBorder(inner, pixels // 4, pixels // 4, pixels // 4, pixels // 4, cv2.BORDER_CONSTANT, value=255)


def render(tag_id, rvec, tvec):
    """光学座標でrvec・tvecに置いたタグを、Kのカメラで写した画像。"""
    img = marker_image(tag_id)
    n = img.shape[0]
    border = n / 6
    s = SIZE / 2
    obj = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]])
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, None)
    src = np.float32([[border, border], [n - border, border], [n - border, n - border], [border, n - border]])
    h = cv2.getPerspectiveTransform(src, proj.reshape(4, 2).astype(np.float32))
    return cv2.warpPerspective(img, h, (640, 480), borderValue=255)


def detect(image):
    d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco, 'ArucoDetector'):
        corners, ids, _ = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters()).detectMarkers(image)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(image, d, parameters=cv2.aruco.DetectorParameters_create())
    s = SIZE / 2
    square = np.array([[-s, s, 0], [s, s, 0], [s, -s, 0], [-s, -s, 0]])
    found = solve_tag(square, corners[0].reshape(4, 2).astype(np.float64), K, np.zeros(5))
    assert found is not None
    return int(ids.ravel()[0]), *found


def test_tag_seen_ahead_and_turned():
    # 1.5m先に、ロボットから見て左へ30度回った向き(面の手前向きがbaseで180-30度)で貼ったタグ。
    turn = math.radians(30)
    # タグのx(右)・y(上)・z(手前)をbaseで書き、光学座標へ直す。
    z = np.array([math.cos(math.pi - turn), math.sin(math.pi - turn), 0.0])
    y = np.array([0.0, 0.0, 1.0])
    x = np.cross(y, z)
    r_base = np.stack([x, y, z], axis=1)
    r_opt = OPTICAL_TO_BASE.T @ r_base
    t_opt = OPTICAL_TO_BASE.T @ np.array([1.5, 0.2, 0.0])
    rvec, _ = cv2.Rodrigues(r_opt)
    tag_id, rvec_found, tvec_found = detect(render(7, rvec, t_opt))
    assert tag_id == 7
    x, y, yaw = tag_pose_2d(rvec_found, tvec_found, (OPTICAL_TO_BASE, np.zeros(3)))
    assert abs(x - 1.5) < 0.03 and abs(y - 0.2) < 0.03
    assert abs(math.atan2(math.sin(yaw - (math.pi - turn)), math.cos(yaw - (math.pi - turn)))) < math.radians(3)


def test_robot_pose_from_tag():
    tag_in_map = (3.0, 1.0, math.pi)
    tag_in_base = (2.0, 0.0, math.pi)
    x, y, yaw = compose(tag_in_map, inverse(tag_in_base))
    assert abs(x - 1.0) < 1e-9 and abs(y - 1.0) < 1e-9 and abs(math.sin(yaw)) < 1e-9 and math.cos(yaw) > 0
