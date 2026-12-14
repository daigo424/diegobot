import json
import math
import os
import threading
import time

import rclpy
import uvicorn
from amr_interfaces.action import ApproachObject, BackUp, PickObject, PlaceObject, SearchObject
from amr_interfaces.msg import DetectedObject
from action_msgs.msg import GoalStatus
from amr_manipulation.ros_util import send, wait
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from fastapi import Depends, FastAPI, HTTPException
from fastapi.openapi.docs import get_redoc_html
from fastapi.security import HTTPAuthorizationCredentials, HTTPBearer
from nav2_msgs.action import NavigateToPose
from pydantic import BaseModel, Field
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectoryPoint

QUERIES_DESCRIPTION = (
    'English short noun phrases for the object, including paraphrases because the detector recognizes '
    'some wordings better than others (e.g. ["block", "cube", "box"]). Do not put the color here.')
COLOR_DESCRIPTION = (
    'Color name to filter by, or empty for any color. One of: red, orange, yellow, green, cyan, blue, purple, '
    'pink, white, gray, black.')
TARGET_NAME_DESCRIPTION = (
    "A specific object named in the user's own words, without translating (e.g. a character name). Leave empty "
    'for a generic object. When set, put broad categories in queries (e.g. ["figurine", "toy figure"]); the robot '
    'identifies the object by appearance and ignores color.')


class Target(BaseModel):
    queries: list[str] = Field(..., description=QUERIES_DESCRIPTION)
    color: str = Field('', description=COLOR_DESCRIPTION)
    target_name: str = Field('', description=TARGET_NAME_DESCRIPTION)


class PlaceRequest(BaseModel):
    release_here: bool = Field(False, description='Just open the gripper where the arm is, instead of putting the '
                                                  'object down on the floor in front of the robot.')
    upright: bool = Field(False, description='Stand the held block up on its short end on the floor in front of '
                                             'the robot, instead of laying it down.')


class GoToRequest(BaseModel):
    goal_name: str = Field(..., description='Name of a place registered on the map. Get the names with list_goals.')


class GoalList(BaseModel):
    names: list[str]


class BackUpRequest(BaseModel):
    distance_m: float = Field(0.1, gt=0.0, le=0.3, description='How far to move back in meters.')


class ObjectInfo(BaseModel):
    label: str
    color: str
    score: float
    distance_m: float = Field(..., description='Horizontal distance from the robot.')
    direction_deg: float = Field(..., description='Direction from the robot front; positive is left.')


class ActionResult(BaseModel):
    success: bool
    status: str = Field(..., description='Result code, e.g. SUCCESS, NOT_FOUND, OUT_OF_REACH.')
    message: str
    object: ObjectInfo | None = None
    candidate_count: int | None = Field(None, description='Number of candidates not identified yet (with '
                                                          'FOUND_UNIDENTIFIED or NO_MATCH).')


class State(BaseModel):
    holding: bool = Field(..., description='Whether the gripper is holding an object, judged from how far it is closed.')
    held_object: ObjectInfo | None = None
    last_action: str
    last_status: str


def code_name(result_type, code):
    """アクションの結果の型の定数(SUCCESS=0等)から、値に対応する名前を引く。"""
    names = {getattr(result_type, n): n for n in dir(result_type) if n.isupper() and isinstance(getattr(result_type, n), int)}
    return names.get(code, str(code))


def object_info(obj, with_color=True):
    if obj is None or not obj.position_valid:
        return None
    p = obj.position.point
    # 色は物の画素の多数決で、名前で指定した物の見た目の説明には使えないため、色で探したときだけ返す。
    return ObjectInfo(label=obj.label, color=obj.color if with_color else '', score=round(obj.score, 2),
                      distance_m=round(math.hypot(p.x, p.y), 2), direction_deg=round(math.degrees(math.atan2(p.y, p.x))))


class TargetMemory:
    """近づく動作が見分けて測った対象(odom基準)を、次のつかむ動作まで持っておく。
    別の物へ向かった後で前の物を渡さないよう、つかむ以外の動作を始めたときと、時間が経ったときに捨てる。"""

    def __init__(self, lifetime):
        self.lifetime = lifetime
        self.kept = None

    def keep(self, obj):
        self.kept = (obj, time.monotonic())

    def drop(self):
        self.kept = None

    def take(self):
        kept, self.kept = self.kept, None
        if kept is None or time.monotonic() - kept[1] > self.lifetime:
            return None
        return kept[0]


class RobotToolsNode(Node):
    def __init__(self):
        super().__init__('robot_tools')
        self.timeout = self.declare_parameter('action_timeout', 300.0).value
        self.target = TargetMemory(self.declare_parameter('target_lifetime', 120.0).value)
        # 'vla'なら学習したポリシー(vla_pick)でつかむ。ポリシーは記録した範囲の置き場所しか知らないため、
        # 近づく動作もその範囲の真ん中に物が来る所(vla_target、base_linkから前・左[m])で止める。
        self.pick_method = self.declare_parameter('pick_method', 'moveit').value
        self.vla_target = self.declare_parameter('vla_target', [0.17, 0.10]).value
        # ポリシーが学んだのは寝かせた積み木だけなので、縦に長い物(manipulatorのside_ratioと同じ判定)と名前で指定した物は
        # 'vla'でもMoveItでつかむ(近づく動作も、縦に長い物は横からつかむ位置に止まる)。
        self.side_ratio = self.declare_parameter('side_ratio', 1.2).value
        group = ReentrantCallbackGroup()
        self.action_clients = {
            'search': ActionClient(self, SearchObject, '/behavior_server/search', callback_group=group),
            'approach': ActionClient(self, ApproachObject, '/behavior_server/approach', callback_group=group),
            'pick': ActionClient(self, PickObject, '/vla/pick' if self.pick_method == 'vla' else '/manipulator/pick',
                                 callback_group=group),
            'pick_moveit': ActionClient(self, PickObject, '/manipulator/pick', callback_group=group),
            'place': ActionClient(self, PlaceObject, '/manipulator/place', callback_group=group),
            'back_up': ActionClient(self, BackUp, '/behavior_server/back_up', callback_group=group),
        }
        self.navigate_client = ActionClient(self, NavigateToPose, '/navigate_to_pose', callback_group=group)
        self.arm_client = ActionClient(self, FollowJointTrajectory, '/arm_group_controller/follow_joint_trajectory',
                                       callback_group=group)
        # Nav2の車体の外形はアームを上に向けた姿勢で車体に収まる前提なので、走る前にこの姿勢へ動かす。空なら動かさない。
        self.travel_joints = self.declare_parameter(
            'travel_arm_joints', ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll']).value
        self.travel_positions = self.declare_parameter('travel_arm_positions', [0.0, -1.65, 1.4, -1.0, -1.5708]).value
        self.arm_velocity = self.declare_parameter('travel_arm_velocity', 0.5).value
        self.joints = {}
        # 行き先は地図のノード(nav_map)がスマホの地図のタブで編集された分も含めて出し直す。
        self.goals = {}
        self.create_subscription(String, '/nav_map/zones', self.on_zones,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=group)
        # 持っているかは、覚えている結果ではなく今のグリッパーの開き具合で見る(起動し直すと覚えた結果は消えるため)。
        # 閉じきっていれば空振り、開いていれば何も持っていない(置く動作と同じ判定)。
        self.holding_range = self.declare_parameter('holding_gripper_range', [-0.10, 0.5]).value
        self.gripper = None
        self.create_subscription(JointState, '/joint_states', self.on_joint_states, qos_profile_sensor_data,
                                 callback_group=group)
        self.lock = threading.Lock()
        self.held = None
        self.holding = False
        self.last_action, self.last_status = 'none', 'none'

    def on_joint_states(self, msg):
        self.joints.update(zip(msg.name, msg.position))
        if 'gripper' in msg.name:
            self.gripper = msg.position[msg.name.index('gripper')]

    def on_zones(self, msg):
        try:
            self.goals = {g['name']: g for g in json.loads(msg.data).get('goals', [])}
        except (ValueError, KeyError, TypeError) as e:
            self.get_logger().warn(f'bad zones message: {e}')

    def goal_names(self):
        return sorted(self.goals)

    def move_arm_to_travel(self):
        if not self.travel_positions:
            return True
        if not all(j in self.joints for j in self.travel_joints):
            return False
        distance = max(abs(p - self.joints[j]) for j, p in zip(self.travel_joints, self.travel_positions))
        duration = max(1.0, distance / self.arm_velocity)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(self.travel_joints)
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=list(self.travel_positions),
            time_from_start=Duration(sec=int(duration), nanosec=int(duration % 1 * 1e9)))]
        result = send(self.arm_client, goal, duration + 10.0)
        return result is not None and result.error_code == FollowJointTrajectory.Result.SUCCESSFUL

    def navigate(self, goal_pose):
        """NavigateToPoseを送り、終わった時のGoalStatusを返す(届かなければNone)。"""
        if not self.navigate_client.wait_for_server(timeout_sec=10.0):
            return None, ''
        handle = wait(self.navigate_client.send_goal_async(goal_pose), 15.0)
        if handle is None or not handle.accepted:
            return None, ''
        res = wait(handle.get_result_async(), self.timeout)
        if res is None:
            handle.cancel_goal_async()
            return GoalStatus.STATUS_UNKNOWN, 'timed out'
        return res.status, res.result.error_msg

    def go_to(self, name):
        if not self.lock.acquire(blocking=False):
            raise HTTPException(status_code=409, detail='another action is running')
        try:
            status, message = self.go_to_locked(name)
            self.last_action, self.last_status = 'go_to', status
            return status, message
        finally:
            self.lock.release()

    def go_to_locked(self, name):
        goal = self.goals.get(name)
        if goal is None:
            known = ', '.join(self.goal_names()) or 'none (is navigation running?)'
            return 'UNKNOWN_GOAL', f'no goal named {name}; known goals: {known}'
        if not self.move_arm_to_travel():
            return 'ARM_FAILED', 'could not raise the arm before driving'
        pose = NavigateToPose.Goal()
        pose.pose.header.frame_id = 'map'
        pose.pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.pose.position.x, pose.pose.pose.position.y = float(goal['x']), float(goal['y'])
        yaw = float(goal.get('yaw', 0.0))
        pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        status, error = self.navigate(pose)
        if status is None:
            return 'NO_RESPONSE', 'navigation did not answer (is it running?)'
        if status != GoalStatus.STATUS_SUCCEEDED:
            return 'NAV_FAILED', f'could not reach {name}' + (f': {error}' if error else '')
        return 'SUCCESS', f'arrived at {name}'

    def gripper_holding(self):
        if self.gripper is None:
            return self.holding
        return self.holding_range[0] < self.gripper < self.holding_range[1]

    def pick_action(self, target, target_name):
        """つかむ動作に使うアクションの名前。"""
        if self.pick_method != 'vla':
            return 'pick'
        e = target.obb_extents if target is not None else None
        tall = target is not None and target.obb_valid and e.z > self.side_ratio * e.x
        return 'pick_moveit' if tall or target_name else 'pick'

    def run(self, name, action_type, goal):
        # 車体とアームは1つなので、HTTPの呼び出しが重なっても動作は1つずつにする。
        if not self.lock.acquire(blocking=False):
            raise HTTPException(status_code=409, detail='another action is running')
        try:
            result = send(self.action_clients[name], goal, self.timeout)
            if result is None:
                status, message = 'NO_RESPONSE', f'{name} did not answer (is the server running?)'
            else:
                status, message = code_name(action_type.Result, result.error_code), result.message
            self.last_action, self.last_status = 'pick' if name.startswith('pick') else name, status
            return status, message, result
        finally:
            self.lock.release()


def create_app(node, api_key):
    app = FastAPI(
        title='diegobot robot tools',
        version='0.1.0',
        description='Tools to control a small mobile robot with an arm. Typical flow to fetch an object: '
                    'search -> approach -> pick, then approach a place and place. Each call blocks until the '
                    'robot finishes (it can take tens of seconds).',
        servers=[{'url': os.environ.get('ROBOT_TOOLS_PUBLIC_URL', 'http://localhost:8090')}],
        redoc_url=None,
    )

    # FastAPIの既定のReDocの画面は試作版(redoc@next)を読み込み、版が上がると真っ白になるため、版を固定する。
    @app.get('/redoc', include_in_schema=False)
    def redoc():
        return get_redoc_html(openapi_url=app.openapi_url, title=f'{app.title} - ReDoc',
                              redoc_js_url='https://cdn.jsdelivr.net/npm/redoc@2.5.4/bundles/redoc.standalone.js')

    # スキーマにBearer認証を載せ、Swagger UIのAuthorizeやDifyの取り込みで使えるようにする。キー未設定なら認証なし。
    bearer = HTTPBearer(auto_error=False)

    def authorize(credentials: HTTPAuthorizationCredentials | None = Depends(bearer)):
        if api_key and (credentials is None or credentials.credentials != api_key):
            raise HTTPException(status_code=401, detail='invalid api key')

    def reply(status, message, result, with_color=True):
        candidates = getattr(result, 'candidates', None)
        return ActionResult(success=status == 'SUCCESS', status=status, message=message,
                            object=object_info(getattr(result, 'object', None), with_color),
                            candidate_count=len(candidates) if candidates else None)

    @app.post('/search', response_model=ActionResult, operation_id='search', dependencies=[Depends(authorize)],
              summary='Look around for an object without driving toward it. With target_name, returns '
                      'FOUND_UNIDENTIFIED when there are candidates too far to identify. Call approach next only '
                      'when the user wants the robot to go to or fetch the object; if the user only asked to '
                      'search, report that candidates were seen but not identified, and do not approach.')
    def search(req: Target):
        node.target.drop()
        goal = SearchObject.Goal(queries=req.queries, color=req.color, target_name=req.target_name)
        return reply(*node.run('search', SearchObject, goal), with_color=not req.target_name)

    @app.post('/approach', response_model=ActionResult, operation_id='approach', dependencies=[Depends(authorize)],
              summary='Find an object and drive to it, stopping where the arm can reach it. With target_name, '
                      'it visits the candidates one by one; NO_MATCH means none of them was the named object.')
    def approach(req: Target):
        node.target.drop()
        goal = ApproachObject.Goal(queries=req.queries, color=req.color, standoff=0.0, target_name=req.target_name)
        if node.pick_method == 'vla' and not req.target_name:
            goal.standoff, goal.lateral = (float(v) for v in node.vla_target)
        status, message, result = node.run('approach', ApproachObject, goal)
        if status == 'SUCCESS' and result.object_odom.position.header.frame_id:
            node.target.keep(result.object_odom)
        return reply(status, message, result, with_color=not req.target_name)

    @app.post('/pick', response_model=ActionResult, operation_id='pick', dependencies=[Depends(authorize)],
              summary='Pick up an object that is within reach in front of the robot. If it returns OUT_OF_REACH or '
                      'NOT_FOUND although the object should be right in front (e.g. right after approach), it may be '
                      'too close to the robot: call back_up once, then pick again with the same arguments. If that '
                      'still fails, call approach and then pick. If it returns GRASP_FAILED, the object may have been pushed: '
                      'call approach and then pick once more.')
    def pick(req: Target):
        target = node.target.take()
        goal = PickObject.Goal(queries=req.queries, color=req.color, target_name=req.target_name,
                               target_object=target or DetectedObject())
        status, message, result = node.run(node.pick_action(target, req.target_name), PickObject, goal)
        if status == 'SUCCESS':
            node.holding, node.held = True, object_info(result.object, not req.target_name)
        elif target is not None and status in ('OUT_OF_REACH', 'NOT_FOUND'):
            # 下がってからつかみ直すときも、近づく動作が見分けた物をつかむ。
            node.target.keep(target)
        return reply(status, message, result, with_color=not req.target_name)

    @app.get('/goals', response_model=GoalList, operation_id='list_goals', dependencies=[Depends(authorize)],
             summary='List the names of places registered on the map that go_to can drive to.')
    def goals():
        return GoalList(names=node.goal_names())

    @app.post('/go_to', response_model=ActionResult, operation_id='go_to', dependencies=[Depends(authorize)],
              summary='Raise the arm and drive to a place registered on the map, avoiding obstacles and keep-out '
                      'areas. Holding an object is fine. UNKNOWN_GOAL lists the known names; NAV_FAILED means no '
                      'path was found or the robot got stuck.')
    def go_to(req: GoToRequest):
        node.target.drop()
        status, message = node.go_to(req.goal_name)
        return ActionResult(success=status == 'SUCCESS', status=status, message=message)

    @app.post('/back_up', response_model=ActionResult, operation_id='back_up', dependencies=[Depends(authorize)],
              summary='Move the robot straight back without turning, to get away from an object that is too close '
                      'to pick. It stops with BLOCKED if something is right behind the robot.')
    def back_up(req: BackUpRequest):
        return reply(*node.run('back_up', BackUp, BackUp.Goal(distance=req.distance_m)))

    @app.post('/place', response_model=ActionResult, operation_id='place', dependencies=[Depends(authorize)],
              summary='Put down the object being held on the floor in front of the robot, or just release it.')
    def place(req: PlaceRequest):
        node.target.drop()
        goal = PlaceObject.Goal(release_here=req.release_here, upright=req.upright)
        status, message, result = node.run('place', PlaceObject, goal)
        if status in ('SUCCESS', 'NOT_HOLDING'):
            node.holding, node.held = False, None
        return reply(status, message, result)

    @app.get('/state', response_model=State, operation_id='get_state', dependencies=[Depends(authorize)],
             summary='Get what the robot is holding and the result of the last action.')
    def state():
        holding = node.gripper_holding()
        return State(holding=holding, held_object=node.held if holding else None, last_action=node.last_action,
                     last_status=node.last_status)

    return app


def main():
    rclpy.init()
    node = RobotToolsNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    threading.Thread(target=executor.spin, daemon=True).start()
    host = node.declare_parameter('host', '0.0.0.0').value
    port = node.declare_parameter('port', 8090).value
    try:
        uvicorn.run(create_app(node, os.environ.get('ROBOT_TOOLS_API_KEY', '')), host=host, port=port)
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
