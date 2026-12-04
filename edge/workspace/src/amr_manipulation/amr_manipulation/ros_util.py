import threading
import time

from amr_interfaces.srv import FindObjects, ResolveObject
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import JointTolerance
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes

# 実行中に止まったと判断するMoveItの結果。これ以外の失敗は計画できなかったものとして扱う。
EXECUTION_ERRORS = {MoveItErrorCodes.CONTROL_FAILED, MoveItErrorCodes.TIMED_OUT, MoveItErrorCodes.PREEMPTED,
                    MoveItErrorCodes.MOTION_PLAN_INVALIDATED_BY_ENVIRONMENT_CHANGE}


def wait(future, timeout):
    """MultiThreadedExecutorで回っているノードから、futureの完了をspinせずに待つ。"""
    done = threading.Event()
    future.add_done_callback(lambda _: done.set())
    return future.result() if done.wait(timeout) else None


def call(client, request, timeout):
    if not client.wait_for_service(timeout_sec=2.0):
        return None
    return wait(client.call_async(request), timeout)


def send(client, goal, timeout, accepted=None):
    # 起動した直後は、負荷の高いラズパイのアクションを見つけるまで数秒かかる。
    if not client.wait_for_server(timeout_sec=10.0):
        return None
    # ラズパイの負荷が高いと、受け付けた返事が数秒遅れて届く。
    handle = wait(client.send_goal_async(goal), 15.0)
    if handle is None or not handle.accepted:
        return None
    if accepted is not None:
        accepted.append(True)
    res = wait(handle.get_result_async(), timeout)
    return res.result if res else None


# まず関節空間で目標へまっすぐ動かす(PilzのPTP)。OMPLは毎回ランダムな道を探し、手首を大きく回す遠回りの道になると
# 手首カメラのケーブルを引っ張る。PTPの道が何かに当たるときだけOMPLで探す。
PLANNERS = (('pilz_industrial_motion_planner', 'PTP'), ('ompl', ''))


def move_joints(move_client, group, names, joints, velocity_scaling, timeout=60.0, execute_client=None):
    """MoveItで関節の目標へ動かし、MoveItErrorCodesの値を返す。execute_client(FollowJointTrajectory)を渡すと、
    MoveItには計画だけさせ、道筋を直してからそこへ送る(PTPの道筋は同じ時刻の点が並ぶことがあり、
    joint_trajectory_controllerが受け取りを断る)。"""
    code = MoveItErrorCodes.FAILURE
    for pipeline, planner in PLANNERS:
        goal = MoveGroup.Goal()
        req = goal.request
        req.pipeline_id = pipeline
        req.planner_id = planner
        req.group_name = group
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = velocity_scaling
        req.max_acceleration_scaling_factor = velocity_scaling
        req.start_state.is_diff = True
        req.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=n, position=float(joints[n]), tolerance_above=0.01, tolerance_below=0.01,
                            weight=1.0) for n in names])]
        goal.planning_options.plan_only = execute_client is not None
        res = send(move_client, goal, timeout)
        code = res.error_code.val if res else MoveItErrorCodes.FAILURE
        if code == MoveItErrorCodes.SUCCESS and execute_client is not None:
            return execute(execute_client, res.planned_trajectory.joint_trajectory, timeout)
        # 計画できたのに実行で失敗したときは、別の計画で動かし直さない。
        if code == MoveItErrorCodes.SUCCESS or code in EXECUTION_ERRORS:
            return code
    return code


def execute(client, trajectory, timeout):
    """時刻が前の点より進んでいない点を除いた道筋をコントローラへ送り、MoveItErrorCodesの値で結果を返す。"""
    points, last = [], -1
    for p in trajectory.points:
        t = p.time_from_start.sec * 1_000_000_000 + p.time_from_start.nanosec
        if t > last:
            points.append(p)
            last = t
    trajectory.points = points
    goal = with_goal_tolerance(FollowJointTrajectory.Goal(trajectory=trajectory))
    for attempt in range(3):
        if attempt:
            # 負荷の高いラズパイは、受け付けの返事を落とすことがある。受け付けられなければアームは動いていないので送り直す。
            time.sleep(2.0)
        accepted = []
        res = send(client, goal, last / 1e9 + timeout, accepted)
        if accepted:
            break
    if res is None or res.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
        return MoveItErrorCodes.CONTROL_FAILED
    return MoveItErrorCodes.SUCCESS


def find_objects(find_client, queries, color, attempts, min_score=0.0, timeout=15.0):
    """object_finderで探し、深度のある物を色で絞ってスコア順に返す。(objects, message)。"""
    # YOLOEは色の語があると物の種類の確信度が上がる一方、色の違う物も拾うため、色は判定結果でも絞る。
    targets = [f'{color} {q}'.strip() for q in queries if q.strip()]
    message = 'object_finder did not answer'
    # ラズパイの負荷で画像が遅れて届くとobject_finderは古いとして断り、アームを動かした直後は写っていても
    # 検出されない画像があるため、別の画像で探し直す。
    for i in range(attempts):
        if i:
            time.sleep(0.5)
        response = call(find_client, FindObjects.Request(queries=targets, min_score=float(min_score)), timeout)
        if response is None:
            continue
        if not response.success:
            message = response.message
            continue
        objects = [o for o in response.objects if o.position_valid and (not color or o.color == color)]
        objects.sort(key=lambda o: o.score, reverse=True)
        message = f'no {" / ".join(targets)} with depth'
        if objects:
            return objects, ''
    return [], message


def resolve_object(resolve_client, target_name, queries, exclude, timeout=60.0):
    """object_resolverで名前の物を見分ける。応答が無ければNone。VLMの応答と1回のやり直しを待てるよう、待ち時間は長めにする。"""
    return call(resolve_client, ResolveObject.Request(target_name=target_name, queries=list(queries),
                                                      exclude=list(exclude)), timeout)


# 腕を前に伸ばした姿勢では、肩のサーボが重さで目標より少し手前に止まり、コントローラの既定の許容(0.05rad、1秒)を
# 越えて失敗になる。指令ごとに許容を広げる。
GOAL_TOLERANCE = 0.1
GOAL_TIME_TOLERANCE = 2.0


def with_goal_tolerance(goal):
    goal.goal_tolerance = [JointTolerance(name=n, position=GOAL_TOLERANCE) for n in goal.trajectory.joint_names]
    goal.goal_time_tolerance = Duration(sec=int(GOAL_TIME_TOLERANCE),
                                        nanosec=int(GOAL_TIME_TOLERANCE % 1 * 1e9))
    return goal
