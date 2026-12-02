"""rv2aj_web: watch and command the RV-2AJ digital twin from a browser.

    ros2 launch rv2aj_web web.launch.py hardware:=mock      # or gz, or real port:=/dev/ttyUSB0

Safety is enforced HERE, not in the web page:
  * a password for everything; only one browser at a time may take control
  * the robot is never moved without a preview first (plan -> show -> confirm)
  * REAL robot: typed confirmation to take control, a warning above 30 % speed, and HOLD-TO-MOVE:
    the browser must keep sending 'hold' while the button is pressed; if it stops
    (button released, tab closed, network lost) the motion is cancelled AND the servos
    are switched off, which is the only immediate stop the serial protocol offers
  * MELFA text programs play in simulation only. Step programs built in the page (waypoints,
    gripper, waits) also run on the REAL robot, but only from a fresh check of the whole program,
    from the pose it was checked at, at the speed it was checked at, and while the button is held
  * STOP cancels motion (and in REAL mode switches the servos off). It is NOT an E-stop.
"""
import hmac
import json
import math
import os
import secrets
import socket
import threading
import time
import traceback
import uuid

import rclpy
from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (BoundingVolume, CollisionObject, Constraints, JointConstraint, MotionPlanRequest,
                             MoveItErrorCodes, PlanningOptions, PlanningScene, PositionConstraint, RobotState)
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
from rcl_interfaces.msg import Log
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from rv2aj_melfa import kinematics as kin
from rv2aj_melfa import workspace as ws_calc
from rv2aj_melfa.parser import MelfaSyntaxError, parse
from rv2aj_melfa.planner import Issue, plan as melfa_plan
from rv2aj_web import sequence as seqmod
from rv2aj_web.robot_model import RobotModel
from rv2aj_web.ws_server import StaticFiles, WebServer, WebSocketClosed

ARM = ['j1', 'j2', 'j3', 'j5', 'j6']
FINGER = 'gripper_finger_joint'
SPEED_CAP = {'REAL': (10, 100), 'SIM': (50, 100)}    # (default, maximum) in %
FAST_WARNING = 30                                     # REAL: warn above this speed (%)
HOLD_TIMEOUT = 0.35                                    # s without 'hold' messages -> stop (REAL)
PLAN_MAX_AGE = 120.0                                   # s a preview stays valid


def wait_future(future, timeout):
    end = time.monotonic() + timeout
    while not future.done():
        if time.monotonic() > end:
            raise TimeoutError('no answer from ROS in time')
        time.sleep(0.01)
    return future.result()


def _dur(t):
    return rclpy.duration.Duration(seconds=t).to_msg()


class Session:
    def __init__(self, ws):
        self.ws = ws
        self.id = uuid.uuid4().hex[:8]
        self.authed = False
        self.last_hold = 0.0
        self.sequence = None       # this browser's last checked step program


class Twin(Node):
    """ROS side: robot state, mode detection, MoveIt and controller calls."""

    def __init__(self):
        super().__init__('rv2aj_web')
        cb = ReentrantCallbackGroup()
        self.joints = {}
        self.joints_stamp = 0.0
        self.model = None
        self.model_version = 0
        self.mode, self.sim_kind, self.moveit = 'NO ROBOT', '', False
        self.log_lines = []
        self.log_lock = threading.Lock()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(JointState, '/joint_states', self._on_joints, 20, callback_group=cb)
        self.create_subscription(String, '/robot_description', self._on_description, latched, callback_group=cb)
        self.create_subscription(Log, '/rosout', self._on_rosout, 50, callback_group=cb)
        self.move = ActionClient(self, MoveGroup, '/move_action', callback_group=cb)
        self.execute = ActionClient(self, ExecuteTrajectory, '/execute_trajectory', callback_group=cb)
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory',
                                callback_group=cb)
        self.gripper = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd', callback_group=cb)
        self.validity = self.create_client(GetStateValidity, '/check_state_validity', callback_group=cb)
        self.scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene', callback_group=cb)
        self.servo_srv = self.create_client(SetBool, '/rv2aj_driver/servo', callback_group=cb)
        self.alarm_srv = self.create_client(Trigger, '/rv2aj_driver/reset_alarm', callback_group=cb)
        self.create_timer(1.0, self._detect_mode, callback_group=cb)
        # MoveIt's trajectory execution manager stops on the string "stop" here
        self.exec_event = self.create_publisher(String, '/trajectory_execution_event', 10)

    # ---- inputs ----------------------------------------------------------------------------
    def _on_joints(self, msg):
        self.joints.update(zip(msg.name, msg.position))
        self.joints_stamp = time.monotonic()

    def _on_description(self, msg):
        try:
            self.model = RobotModel(msg.data)
            self.model_version += 1
            self.log('info', 'robot description loaded')
        except Exception as exc:
            self.log('error', f'could not read the robot description: {exc}')

    # known, harmless start-up messages that would otherwise hide real problems in the log
    _NOISE = ('FIFO', 'Octomap', 'octomap', 'No 3D sensor', 'planning volume was not specified',
              'Found empty JointState', '[Deprecated]', 'Executor is not available', 'statistics initialized',
              'Desired controller update period', 'resource manager is not yet initialized',
              'Waiting RM', 'Waiting for data on', "Tried to remove world object 'web_floor'")

    def _on_rosout(self, msg):
        if msg.level >= Log.WARN and msg.name not in ('rv2aj_web',) and 'pal_statistics' not in msg.name \
                and not any(n in msg.msg for n in self._NOISE):
            self.log('warn' if msg.level == Log.WARN else 'error', f'[{msg.name}] {msg.msg}')
        elif msg.name == 'rv2aj_driver':
            self.log('info', f'[driver] {msg.msg}')

    def log(self, level, text):
        with self.log_lock:
            self.log_lines.append({'time': time.strftime('%H:%M:%S'), 'level': level, 'text': text[:400]})
            del self.log_lines[:-500]

    def _detect_mode(self):
        names = set(self.get_node_names())
        self.moveit = 'move_group' in names
        if 'rv2aj_driver' in names:
            self.mode = 'REAL' if self.arm.server_is_ready() else 'MIRROR'
        elif 'controller_manager' in names:
            self.mode = 'SIM'
            self.sim_kind = 'Gazebo' if self.count_publishers('/clock') > 0 else 'fake hardware'
        else:
            self.mode = 'NO ROBOT'

    # ---- helpers ---------------------------------------------------------------------------
    def arm_deg(self):
        if not all(j in self.joints for j in ARM):
            return None
        return [math.degrees(self.joints[j]) for j in ARM]

    def check_state(self, q_deg):
        state = RobotState(joint_state=JointState(name=ARM, position=[math.radians(v) for v in q_deg]),
                           is_diff=True)
        res = wait_future(self.validity.call_async(GetStateValidity.Request(group_name='arm', robot_state=state)), 5)
        pairs = sorted({tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in res.contacts})
        return res.valid, pairs

    def set_floor(self, z_mm):
        obj = CollisionObject(id='web_floor', operation=CollisionObject.ADD if z_mm is not None
                              else CollisionObject.REMOVE)
        obj.header.frame_id = 'base_link'
        if z_mm is not None:
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2.0, 2.0, 0.02])]
            p = Pose()
            p.position.z, p.orientation.w = z_mm / 1000.0 - 0.0105, 1.0
            obj.primitive_poses = [p]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [obj]
        wait_future(self.scene.call_async(ApplyPlanningScene.Request(scene=scene)), 5)

    def servo(self, on):
        if not self.servo_srv.service_is_ready():
            return False, 'driver servo service not available'
        res = wait_future(self.servo_srv.call_async(SetBool.Request(data=on)), 10)
        return res.success, res.message


class TwinApp:
    """Web side: sessions, password, control lock, commands, state broadcast."""

    def __init__(self, node, password, static_dir, package_dirs):
        self.node = node
        self.password = password
        self.files = StaticFiles(static_dir, package_dirs)
        self.sessions = {}
        self.lock = threading.RLock()
        self.controller = None             # session id holding control
        self.speed = {'REAL': SPEED_CAP['REAL'][0], 'SIM': SPEED_CAP['SIM'][0]}
        self.plans = {}                    # id -> {'traj', 'start', 'time', 'kind'}
        self.job = None                    # description of what is running
        self.job_lock = threading.Lock()
        self.active_goal = None            # goal handle being executed
        self.stop_flag = threading.Event()
        self.servo_state = None            # REAL: last commanded servo state
        self.program = None                # last checked program (segments, start)
        self.log_sent = {}
        threading.Thread(target=self._broadcast_loop, daemon=True).start()
        threading.Thread(target=self._hold_monitor, daemon=True).start()

    # ---- HTTP / WebSocket entry points ---------------------------------------------------
    def resolve_file(self, path):
        return self.files.resolve(path)

    def on_websocket(self, ws):
        s = Session(ws)
        with self.lock:
            self.sessions[s.id] = s
        try:
            while True:
                text = ws.recv()
                try:
                    msg = json.loads(text)
                except ValueError:
                    continue
                self._dispatch(s, msg)
        except WebSocketClosed:
            pass
        finally:
            with self.lock:
                self.sessions.pop(s.id, None)
                if self.controller == s.id:
                    self.controller = None
                    # a step program may repeat until stopped, so it stops in simulation too
                    if self.job and (self.node.mode == 'REAL' or self.job == 'sequence'):
                        self._stop('controlling browser disconnected')
                    self.node.log('info', 'control released (browser disconnected)')

    # ---- dispatch ------------------------------------------------------------------------
    def _dispatch(self, s, msg):
        cmd = msg.get('cmd')
        if cmd == 'login':
            given = str(msg.get('password', '')).strip()          # pasted passwords often carry spaces
            ok = hmac.compare_digest(given.encode(), self.password.strip().encode())
            if not ok:
                self.node.get_logger().warn(f'login failed from {s.ws.peer} (wrong password, {len(given)} characters)')
                time.sleep(1.0)                                   # slow down guessing
                return self._send(s, {'t': 'login', 'ok': False,
                                      'message': 'Wrong password. Copy it from the terminal line "RV-2AJ web twin on ..."'})
            self.node.get_logger().info(f'browser logged in from {s.ws.peer}')
            s.authed = True
            self._send(s, {'t': 'login', 'ok': True})
            return self._send_model(s)
        if not s.authed:
            return self._send(s, {'t': 'login', 'ok': False, 'message': 'please log in'})
        if cmd == 'hold':
            s.last_hold = time.monotonic()
            return
        handlers = {
            'take_control': self._take_control, 'release_control': self._release_control,
            'set_speed': self._set_speed, 'plan': self._plan, 'execute': self._execute, 'stop': self._cmd_stop,
            'servo': self._cmd_servo, 'reset_alarm': self._cmd_reset_alarm, 'gripper': self._gripper,
            'program_check': self._program_check, 'program_play': self._program_play,
            'workspace': self._workspace, 'cycle': self._cycle, 'preview_joints': self._preview_joints,
            'pose': self._pose, 'sequence_check': self._sequence_check, 'sequence_run': self._sequence_run,
            'sequence_export': self._sequence_export,
        }
        if cmd not in handlers:
            return self._reply(s, cmd, False, f'unknown command {cmd!r}')
        try:
            handlers[cmd](s, msg)
        except (kin.KinematicsError, ValueError, KeyError, TypeError) as exc:   # bad input: tell the user
            self._reply(s, cmd, False, str(exc))
        except Exception as exc:     # never let one bad command kill the session
            self.node.log('error', f'{cmd}: {exc}')
            self._reply(s, cmd, False, str(exc))
            traceback.print_exc()

    def _send(self, s, obj):
        try:
            s.ws.send(obj)
        except WebSocketClosed:
            pass

    def _reply(self, s, cmd, ok, message='', **extra):
        self._send(s, {'t': 'result', 'cmd': cmd, 'ok': ok, 'message': message, **extra})

    def _send_model(self, s):
        model = self.node.model
        if model is None:
            return
        self._send(s, {'t': 'model', 'version': self.node.model_version, 'visuals': model.visuals(),
                       'joints': model.joint_info()})
        s.model_version = self.node.model_version

    # ---- control ---------------------------------------------------------------------------
    def _mode_key(self):
        return 'REAL' if self.node.mode == 'REAL' else 'SIM'

    def _require_control(self, s, cmd, motion=True):
        mode = self.node.mode
        if self.controller != s.id:
            self._reply(s, cmd, False, 'take control first')
            return False
        if motion and mode in ('MIRROR', 'NO ROBOT'):
            self._reply(s, cmd, False, f'cannot move in {mode} mode')
            return False
        if motion and not self.node.moveit:
            self._reply(s, cmd, False, 'MoveIt (move_group) is not running')
            return False
        return True

    def _take_control(self, s, msg):
        with self.lock:
            if self.controller not in (None, s.id) and self.controller in self.sessions:
                return self._reply(s, 'take_control', False, 'another browser has control')
            if self.node.mode == 'REAL' and msg.get('confirm') != 'REAL':
                return self._reply(s, 'take_control', False, 'type REAL to confirm control of the real robot')
            self.controller = s.id
        self.node.log('warn' if self.node.mode == 'REAL' else 'info',
                      f'control taken ({self.node.mode}) from {s.ws.peer}')
        self._reply(s, 'take_control', True)

    def _release_control(self, s, msg):
        with self.lock:
            if self.controller == s.id:
                self.controller = None
        self._reply(s, 'release_control', True)

    def _set_speed(self, s, msg):
        if not self._require_control(s, 'set_speed', motion=False):
            return
        key = self._mode_key()
        value = max(1, min(int(msg.get('value', 10)), SPEED_CAP[key][1]))
        self.speed[key] = value
        if key == 'REAL' and value > FAST_WARNING:
            text = (f'speed {value} %: above {FAST_WARNING} % the real arm moves fast. '
                    'Keep the area clear and the E-stop within reach.')
            self.node.log('warn', text)
            return self._reply(s, 'set_speed', True, text)
        self._reply(s, 'set_speed', True, f'speed cap {value} %')

    # ---- planning (always a preview first) -------------------------------------------------
    def _plan(self, s, msg):
        if not self._require_control(s, 'plan'):
            return
        if self.job:
            return self._reply(s, 'plan', False, f'busy: {self.job}')
        start = self.node.arm_deg()
        if start is None:
            return self._reply(s, 'plan', False, 'no joint states from the robot')
        kind = msg.get('kind')
        if kind == 'joints':
            target = [float(msg['joints'][j]) for j in ARM]               # degrees
            kin.check_limits(target)
            goal = self._joint_constraints(target)
        elif kind == 'point':
            x, y, z = float(msg['x']), float(msg['y']), float(msg['z'])    # mm, flange
            if msg.get('down', True):
                # tool pointing down (B = 180): A = J1*cos(B) + J6 = J6 - J1. Keep the current J6.
                a = start[4] - math.degrees(math.atan2(y, x))
                target = kin.ik((x, y, z, a, 180.0), flags=6)
                goal = self._joint_constraints(target)
            else:
                goal = self._point_constraint(x, y, z)
        elif kind == 'named':
            named = {'home': [0, 0, 0, 0, 0], 'ready': [0, 21.19, 72.78, 86.03, 0]}
            if msg.get('name') not in named:
                return self._reply(s, 'plan', False, 'unknown pose')
            goal = self._joint_constraints(named[msg['name']])
        else:
            return self._reply(s, 'plan', False, 'unknown plan kind')
        threading.Thread(target=self._plan_worker, args=(s, goal), daemon=True).start()

    def _joint_constraints(self, q_deg):
        c = Constraints()
        for name, v in zip(ARM, q_deg):
            c.joint_constraints.append(JointConstraint(joint_name=name, position=math.radians(v),
                                                       tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0))
        return c

    def _point_constraint(self, x, y, z):
        c = Constraints()
        pc = PositionConstraint(link_name='tool0', weight=1.0)
        pc.header.frame_id = 'base_link'
        p = Pose()
        p.position.x, p.position.y, p.position.z, p.orientation.w = x / 1000, y / 1000, z / 1000, 1.0
        pc.constraint_region = BoundingVolume(primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE,
                                                                         dimensions=[0.001])], primitive_poses=[p])
        c.position_constraints = [pc]
        return c

    def _plan_worker(self, s, goal):
        with self.job_lock:
            self.job = 'planning'
        try:
            scale = self.speed[self._mode_key()] / 100.0
            req = MotionPlanRequest(group_name='arm', num_planning_attempts=5, allowed_planning_time=5.0,
                                    max_velocity_scaling_factor=scale, max_acceleration_scaling_factor=scale)
            req.goal_constraints = [goal]
            handle = wait_future(self.node.move.send_goal_async(
                MoveGroup.Goal(request=req, planning_options=PlanningOptions(plan_only=True))), 10)
            result = wait_future(handle.get_result_async(), 30).result
            if result.error_code.val != MoveItErrorCodes.SUCCESS:
                return self._reply(s, 'plan', False, f'no collision-free path (MoveIt error {result.error_code.val}): '
                                   'target out of reach, outside a joint range, or blocked')
            traj = result.planned_trajectory
            jt = traj.joint_trajectory
            pid = uuid.uuid4().hex[:8]
            self.plans = {pid: {'traj': traj, 'time': time.monotonic(), 'kind': 'motion'}}
            duration = jt.points[-1].time_from_start.sec + jt.points[-1].time_from_start.nanosec * 1e-9
            frames = self._frames([[p.positions[jt.joint_names.index(j)] for j in ARM] for p in jt.points])
            end_deg = [math.degrees(jt.points[-1].positions[jt.joint_names.index(j)]) for j in ARM]
            self._reply(s, 'plan', True, f'preview ready: {duration:.1f} s at {self.speed[self._mode_key()]} %',
                        plan_id=pid, frames=frames, duration=duration, end_joints=end_deg,
                        end_tool=list(kin.fk(end_deg)))
        except Exception as exc:
            self._reply(s, 'plan', False, str(exc))
        finally:
            with self.job_lock:
                self.job = None

    def _frames(self, arm_points_rad, max_frames=60):
        """Link poses for a series of arm joint vectors (other joints as they are now)."""
        model = self.node.model
        if model is None or not arm_points_rad:
            return []
        step = max(1, len(arm_points_rad) // max_frames)
        pts = arm_points_rad[::step]
        if pts[-1] is not arm_points_rad[-1]:
            pts.append(arm_points_rad[-1])
        base = dict(self.node.joints)
        out = []
        for q in pts:
            j = dict(base)
            j.update(zip(ARM, q))
            out.append(model.link_poses(j))
        return out

    def _preview_joints(self, s, msg):
        """Ghost robot for slider values (no planning, just where the arm would be)."""
        q = [math.radians(float(msg['joints'][j])) for j in ARM]
        self._send(s, {'t': 'ghost', 'frames': self._frames([q])})

    # ---- executing --------------------------------------------------------------------------
    def _execute(self, s, msg):
        if not self._require_control(s, 'execute'):
            return
        plan = self.plans.get(msg.get('plan_id'))
        if plan is None or time.monotonic() - plan['time'] > PLAN_MAX_AGE:
            return self._reply(s, 'execute', False, 'preview expired: preview again')
        jt = plan['traj'].joint_trajectory
        now = self.node.arm_deg()
        start = [math.degrees(jt.points[0].positions[jt.joint_names.index(j)]) for j in ARM]
        if now is None or max(abs(a - b) for a, b in zip(now, start)) > 0.5:
            return self._reply(s, 'execute', False, 'the robot moved since the preview: preview again')
        if self.node.mode == 'REAL' and time.monotonic() - s.last_hold > HOLD_TIMEOUT:
            return self._reply(s, 'execute', False, 'hold the Move button to move the real robot')
        with self.job_lock:
            if self.job:
                return self._reply(s, 'execute', False, f'busy: {self.job}')
            self.job = 'moving'
        self.plans.clear()
        self.stop_flag.clear()
        threading.Thread(target=self._execute_worker, args=(s, plan['traj']), daemon=True).start()

    def _execute_worker(self, s, traj):
        try:
            self.node.log('info', f'moving ({self.node.mode})')
            handle = wait_future(self.node.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=traj)), 10)
            self.active_goal = handle
            result = wait_future(handle.get_result_async(), 600).result
            ok = result.error_code.val == MoveItErrorCodes.SUCCESS
            msg = 'done' if ok else ('stopped' if self.stop_flag.is_set() else f'failed (error {result.error_code.val})')
            self._reply(s, 'execute', ok, msg)
            self.node.log('info' if ok else 'warn', f'move {msg}')
        except Exception as exc:
            self._reply(s, 'execute', False, str(exc))
        finally:
            self.active_goal = None
            with self.job_lock:
                self.job = None

    def _cmd_stop(self, s, msg):
        self._stop('STOP pressed')
        self._reply(s, 'stop', True, 'stopped')

    def _stop(self, reason):
        self.stop_flag.set()
        if self.node.mode == 'REAL':
            # servo OFF first: it is the only immediate stop on the serial line (cancelling a goal
            # only takes effect after the MOV that is running)
            ok, text = self.node.servo(False)
            self.servo_state = False if ok else self.servo_state
            self.node.log('warn', f'{reason}: servo OFF ({text})')
        self.node.exec_event.publish(String(data='stop'))   # MoveIt: stop the running trajectory
        goal = self.active_goal
        if goal is not None:
            try:
                fut = goal.cancel_goal_async()
                res = wait_future(fut, 2.0)
                self.node.log('info', f'cancel request: {len(res.goals_canceling)} goal(s) cancelling')
            except Exception as exc:
                self.node.log('warn', f'cancel request failed: {exc}')
        self.node.log('warn' if self.node.mode == 'REAL' else 'info', f'{reason}: motion cancelled')

    def _hold_monitor(self):
        while True:
            time.sleep(0.05)
            if self.node.mode != 'REAL' or self.job not in ('moving', 'sequence'):
                continue
            holder = self.sessions.get(self.controller)
            if holder is None or time.monotonic() - holder.last_hold > HOLD_TIMEOUT:
                self._stop('hold-to-move released')
                while self.job in ('moving', 'sequence'):
                    time.sleep(0.05)

    def _cmd_servo(self, s, msg):
        if not self._require_control(s, 'servo', motion=False):
            return
        ok, text = self.node.servo(bool(msg.get('on')))
        if ok:
            self.servo_state = bool(msg.get('on'))
        self._reply(s, 'servo', ok, text)

    def _cmd_reset_alarm(self, s, msg):
        if not self._require_control(s, 'reset_alarm', motion=False):
            return
        if not self.node.alarm_srv.service_is_ready():
            return self._reply(s, 'reset_alarm', False, 'only available on the real robot')
        res = wait_future(self.node.alarm_srv.call_async(Trigger.Request()), 10)
        self._reply(s, 'reset_alarm', res.success, res.message)

    def _gripper(self, s, msg):
        if not self._require_control(s, 'gripper', motion=False):
            return
        if self.node.mode in ('MIRROR', 'NO ROBOT'):
            return self._reply(s, 'gripper', False, f'cannot use the gripper in {self.node.mode} mode')
        if not self.node.gripper.server_is_ready():
            return self._reply(s, 'gripper', False, 'no gripper controller')

        def work():
            goal = GripperCommand.Goal()
            goal.command.position = 0.0 if msg.get('close') else 0.012
            goal.command.max_effort = 20.0
            try:
                h = wait_future(self.node.gripper.send_goal_async(goal), 10)
                wait_future(h.get_result_async(), 15)
                self._reply(s, 'gripper', True, 'closed' if msg.get('close') else 'opened')
            except Exception as exc:
                self._reply(s, 'gripper', False, str(exc))
        threading.Thread(target=work, daemon=True).start()

    # ---- MELFA programs ----------------------------------------------------------------------
    def _program_check(self, s, msg):
        start = self.node.arm_deg() or [0.0] * 5
        try:
            prog = parse(str(msg.get('text', '')))
        except MelfaSyntaxError as exc:
            return self._reply(s, 'program_check', False, f'syntax error: {exc}')
        segments, issues = melfa_plan(prog, start)
        checked = False
        if self.node.validity.service_is_ready():
            floor = msg.get('floor')
            self.node.set_floor(float(floor) if floor not in (None, '') else None)
            for seg in segments:
                if seg.kind != 'move':
                    continue
                for i, (q, _t) in enumerate(seg.waypoints):
                    if i % 3 and i != len(seg.waypoints) - 1:
                        continue
                    valid, pairs = self.node.check_state(q)
                    if not valid:
                        issues.append(Issue(seg.line, seg.text, f'collision {pairs}', 'error', seg.where))
                        break
            checked = True
        pts = []
        for seg in segments:
            if seg.kind == 'move':
                pts += [[math.radians(v) for v in q] for q, _t in seg.waypoints]
        self.program = {'segments': segments, 'ok': not any(i.severity == 'error' for i in issues)}
        self._reply(s, 'program_check', True, 'checked', collisions_checked=checked,
                    issues=[{'where': i.where, 'text': i.text, 'message': i.message, 'severity': i.severity}
                            for i in sorted(issues, key=lambda i: i.line)],
                    moves=sum(seg.kind == 'move' for seg in segments),
                    cycle_time=sum(seg.duration for seg in segments), frames=self._frames(pts, 80))

    def _program_play(self, s, msg):
        if not self._require_control(s, 'program_play'):
            return
        if self.node.mode != 'SIM':
            return self._reply(s, 'program_play', False, 'programs play in simulation only: run them on the '
                               'controller and watch in MIRROR mode')
        if not self.program or not self.program['ok']:
            return self._reply(s, 'program_play', False, 'check the program first (and fix its errors)')
        with self.job_lock:
            if self.job:
                return self._reply(s, 'program_play', False, f'busy: {self.job}')
            self.job = 'program'
        self.stop_flag.clear()
        threading.Thread(target=self._program_worker, args=(s, self.program['segments']), daemon=True).start()

    def _program_worker(self, s, segments):
        try:
            for seg in segments:
                if self.stop_flag.is_set():
                    return self._reply(s, 'program_play', False, 'stopped')
                self._send(s, {'t': 'program_line', 'where': seg.where, 'text': seg.text})
                if seg.kind == 'move' and seg.duration > 1e-3:
                    goal = FollowJointTrajectory.Goal()
                    goal.trajectory.joint_names = ARM
                    goal.trajectory.points = [JointTrajectoryPoint(positions=[math.radians(v) for v in q],
                                                                   time_from_start=_dur(t)) for q, t in seg.waypoints]
                    h = wait_future(self.node.arm.send_goal_async(goal), 10)
                    self.active_goal = h
                    wait_future(h.get_result_async(), seg.duration + 60)
                    self.active_goal = None
                elif seg.kind == 'hand':
                    goal = GripperCommand.Goal()
                    goal.command.position = 0.0 if seg.close else 0.012
                    goal.command.max_effort = 20.0
                    h = wait_future(self.node.gripper.send_goal_async(goal), 10)
                    wait_future(h.get_result_async(), 15)
                elif seg.kind == 'wait':
                    end = time.monotonic() + seg.duration
                    while time.monotonic() < end and not self.stop_flag.is_set():
                        time.sleep(0.05)
            self._reply(s, 'program_play', True, 'program finished')
        except Exception as exc:
            self._reply(s, 'program_play', False, str(exc))
        finally:
            self.active_goal = None
            with self.job_lock:
                self.job = None

    # ---- step programs (built in the page; run in SIM and on the REAL robot) ---------------------
    def _pose(self, s, msg):
        """Flange pose for joint angles, or joint angles for a tool-down X/Y/Z (J6 kept, as Move to point)."""
        if msg.get('joints') is not None:
            q = [float(v) for v in msg['joints']]
            if len(q) != 5:
                raise ValueError('5 joint values needed (J1 J2 J3 J5 J6)')
        else:
            x, y, z = float(msg['x']), float(msg['y']), float(msg['z'])
            j6 = float(msg.get('j6', 0.0))
            q = kin.ik((x, y, z, j6 - math.degrees(math.atan2(y, x)), 180.0), flags=6)
        self._reply(s, 'pose', True, '', ref=msg.get('ref'), joints=list(q), tool=list(kin.fk(q)))

    def _sequence_export(self, s, msg):
        steps = seqmod.validate(msg.get('steps'))
        text = seqmod.export_melfa(steps, self.speed[self._mode_key()], msg.get('name') or 'program')
        self._reply(s, 'sequence_export', True, 'exported', text=text)

    def _sequence_check(self, s, msg):
        steps = seqmod.validate(msg.get('steps'))
        start = int(msg.get('start', 0))
        if not 0 <= start < len(steps):
            raise ValueError(f'start step must be between 1 and {len(steps)}')
        start_q = self.node.arm_deg()
        if start_q is None:
            return self._reply(s, 'sequence_check', False, 'no joint states from the robot')
        floor = msg.get('floor')
        floor = float(floor) if floor not in (None, '') else None
        repeat = int(msg.get('repeat', 1))
        if not 0 <= repeat <= seqmod.MAX_REPEAT:
            raise ValueError(f'repeat must be between 1 and {seqmod.MAX_REPEAT}, or 0 for until stopped')
        s.sequence = None
        threading.Thread(target=self._sequence_check_worker, args=(s, steps, start, repeat, start_q, floor),
                         daemon=True).start()

    def _sequence_check_worker(self, s, steps, start, repeat, start_q, floor):
        try:
            mode, speed = self.node.mode, self.speed[self._mode_key()]
            first, again, issues = seqmod.plan_program(steps, start, start_q, speed, repeat)
            checked = False
            if self.node.validity.service_is_ready():
                self.node.set_floor(floor)
                for seg, k in first + again:
                    if seg.kind != 'move':
                        continue
                    for i, (q, _t) in enumerate(seg.waypoints):
                        if i % 3 and i != len(seg.waypoints) - 1:
                            continue
                        valid, pairs = self.node.check_state(q)
                        if not valid:
                            hits = ', '.join(f'{a} / {b}' for a, b in pairs) or 'unknown parts'
                            if (k, f'collision: {hits}', 'error') not in issues:
                                issues.append((k, f'collision: {hits}', 'error'))
                            break
                checked = True
            grips = [i for i, st in enumerate(steps) if st['type'] == 'grip' and (i >= start or again)]
            if grips and not self.node.gripper.server_is_ready():
                issues.append((grips[0], 'no gripper controller is running', 'error'))
            info = [{'duration': 0.0, 'issues': []} for _ in steps]
            for seg, k in first:
                info[k]['duration'] += seg.duration
            for seg, k in again:                       # steps before "start at" only run from cycle 2
                if k < start:
                    info[k]['duration'] += seg.duration
            for k, message, severity in issues:
                info[k]['issues'].append({'message': message, 'severity': severity})
            errors = sum(severity == 'error' for _k, _m, severity in issues)
            frames, frame_steps, frame_times = self._sequence_frames(start_q, first + again)
            total = sum(seg.duration for seg, _k in first)
            cycle = sum(seg.duration for seg, _k in again) if again else total
            sid = uuid.uuid4().hex[:8]
            s.sequence = {'id': sid, 'first': first, 'again': again, 'repeat': repeat if again else 1,
                          'start_q': start_q, 'time': time.monotonic(), 'speed': speed, 'mode': mode,
                          'ok': errors == 0, 'collisions_checked': checked, 'count': len(steps) - start, 'start': start}
            self._reply(s, 'sequence_check', True,
                        f'{errors} error(s)' if errors else f'program checked: {total:.1f} s at {speed} %',
                        seq_id=sid, start=start, repeat=repeat if again else 1, steps=info, errors=errors,
                        total=total, cycle_time=cycle, speed=speed, collisions_checked=checked, frames=frames,
                        frame_steps=frame_steps, frame_times=frame_times,
                        markers=[list(kin.fk(st['joints'])[:3]) if st['type'] == 'move' else None for st in steps])
        except Exception as exc:
            traceback.print_exc()
            self._reply(s, 'sequence_check', False, str(exc))

    def _sequence_frames(self, start_q, pairs, max_frames=180):
        """Preview frames for a step program, each tagged with its step and its time from the start."""
        model = self.node.model
        if model is None:
            return [], [], []
        finger = self.node.joints.get(FINGER)
        q = [math.radians(v) for v in start_q]
        pts, t0 = [(q, finger, pairs[0][1] if pairs else 0, 0.0)], 0.0
        for seg, k in pairs:
            if seg.kind == 'move':
                for qd, t in seg.waypoints:
                    q = [math.radians(v) for v in qd]
                    pts.append((q, finger, k, t0 + t))
            else:
                if seg.kind == 'hand' and finger is not None:
                    finger = 0.0 if seg.close else 0.012
                pts.append((q, finger, k, t0 + seg.duration))
            t0 += seg.duration
        stride = max(1, len(pts) // max_frames)
        keep = [i for i in range(len(pts))
                if i % stride == 0 or i == len(pts) - 1 or pts[i][2] != pts[i + 1][2]]
        base = dict(self.node.joints)
        frames = []
        for i in keep:
            q, f, _k, _t = pts[i]
            j = dict(base)
            j.update(zip(ARM, q))
            if f is not None:
                j[FINGER] = f
            frames.append(model.link_poses(j))
        return frames, [pts[i][2] for i in keep], [round(pts[i][3], 3) for i in keep]

    def _sequence_run(self, s, msg):
        if not self._require_control(s, 'sequence_run'):
            return
        seq, mode = s.sequence, self.node.mode
        fail = None
        if seq is None or seq['id'] != msg.get('seq_id') or time.monotonic() - seq['time'] > PLAN_MAX_AGE:
            fail = 'check expired: check the program again'
        elif not seq['ok']:
            fail = 'the check found errors: fix them and check again'
        elif seq['mode'] != mode:
            fail = 'the mode changed since the check: check again'
        elif seq['speed'] != self.speed[self._mode_key()]:
            fail = 'the speed changed since the check: check again'
        elif mode == 'REAL' and not seq['collisions_checked']:
            fail = 'collisions were not checked (MoveIt was not ready): check again'
        else:
            now = self.node.arm_deg()
            if now is None or max(abs(a - b) for a, b in zip(now, seq['start_q'])) > 0.5:
                fail = 'the robot moved since the check: check again'
            elif mode == 'REAL' and time.monotonic() - s.last_hold > HOLD_TIMEOUT:
                fail = 'hold the Run button to run on the real robot'
        if fail:
            return self._reply(s, 'sequence_run', False, fail)
        with self.job_lock:
            if self.job:
                return self._reply(s, 'sequence_run', False, f'busy: {self.job}')
            self.job = 'sequence'
        s.sequence = None                  # one run per check: the robot is somewhere else afterwards
        self.stop_flag.clear()
        threading.Thread(target=self._sequence_worker, args=(s, seq), daemon=True).start()

    def _run_goal(self, client, goal, timeout, what):
        """Send an action goal, wait for it (STOP can cancel it), raise if it did not succeed."""
        handle = wait_future(client.send_goal_async(goal), 10)
        if not handle.accepted:
            raise RuntimeError(f'the {what} controller refused the command')
        self.active_goal = handle
        try:
            res = wait_future(handle.get_result_async(), timeout)
        finally:
            self.active_goal = None
        if self.stop_flag.is_set() or res.status == GoalStatus.STATUS_SUCCEEDED:
            return
        if what == 'gripper' and getattr(res.result, 'stalled', False):
            return                         # closed on a part: the fingers stopped before the end
        detail = getattr(res.result, 'error_string', '') or {
            GoalStatus.STATUS_ABORTED: 'aborted', GoalStatus.STATUS_CANCELED: 'cancelled'}.get(res.status,
                                                                                               f'status {res.status}')
        raise RuntimeError(f'{what} failed ({detail})')

    def _sequence_worker(self, s, seq):
        current, cycle = None, 1

        def progress(step, state):
            self._send(s, {'t': 'sequence_progress', 'step': step, 'state': state, 'cycle': cycle})

        def run_cycle(pairs):
            nonlocal current
            for seg, step in pairs:
                if self.stop_flag.is_set():
                    return
                if step != current:
                    if current is not None:
                        progress(current, 'done')
                    current = step
                    progress(step, 'running')
                if seg.kind == 'move' and seg.duration > 1e-3:
                    goal = FollowJointTrajectory.Goal()
                    goal.trajectory.joint_names = ARM
                    goal.trajectory.points = [JointTrajectoryPoint(positions=[math.radians(v) for v in q],
                                                                   time_from_start=_dur(t)) for q, t in seg.waypoints]
                    self._run_goal(self.node.arm, goal, seg.duration + 60, 'move')
                elif seg.kind == 'hand':
                    goal = GripperCommand.Goal()
                    goal.command.position = 0.0 if seg.close else 0.012
                    goal.command.max_effort = 20.0
                    self._run_goal(self.node.gripper, goal, 15, 'gripper')
                elif seg.kind == 'wait':
                    end = time.monotonic() + seg.duration
                    while time.monotonic() < end and not self.stop_flag.is_set():
                        time.sleep(0.05)
            if current is not None and not self.stop_flag.is_set():
                progress(current, 'done')
                current = None
        try:
            times = 'until stopped' if seq['repeat'] == 0 else f'x{seq["repeat"]}'
            self.node.log('warn' if self.node.mode == 'REAL' else 'info',
                          f'program: {seq["count"]} step(s) from step {seq["start"] + 1}'
                          f'{f", repeating {times}" if seq["again"] else ""} ({self.node.mode})')
            run_cycle(seq['first'])
            while seq['again'] and not self.stop_flag.is_set() and (seq['repeat'] == 0 or cycle < seq['repeat']):
                cycle += 1
                run_cycle(seq['again'])
            if self.stop_flag.is_set():
                if current is not None:
                    progress(current, 'stopped')
                return self._reply(s, 'sequence_run', False, 'stopped', step=current, cycle=cycle)
            self.node.log('info', f'program finished ({cycle} cycle(s))')
            self._reply(s, 'sequence_run', True, 'program finished', cycle=cycle)
        except Exception as exc:
            stopped = self.stop_flag.is_set()
            if current is not None:
                progress(current, 'stopped' if stopped else 'failed')
            text = 'stopped' if stopped else f'step {(current or 0) + 1}: {exc}'
            self.node.log('warn', f'program {text}')
            self._reply(s, 'sequence_run', False, text, step=current, cycle=cycle)
        finally:
            self.active_goal = None
            with self.job_lock:
                self.job = None

    # ---- workspace -----------------------------------------------------------------------------
    def _workspace(self, s, msg):
        def work():
            z = float(msg.get('z', 110))
            pick = (float(msg.get('pick_x', 250)), float(msg.get('pick_y', 0)))
            X, Y, T = ws_calc.cycle_time_map(pick, z, step=float(msg.get('step', 20)),
                                             ovrd=float(msg.get('ovrd', 100)), spd=float(msg.get('spd', 500)))
            _, _, ok = ws_calc.top_view_tool_down(z, step=float(msg.get('step', 20)))
            cells = [[float(x), float(y), None if math.isnan(t) else round(float(t), 3)]
                     for x, y, t, r in zip(X.ravel(), Y.ravel(), T.ravel(), ok.ravel()) if r]
            self._reply(s, 'workspace', True, f'{len(cells)} reachable points', z=z, pick=list(pick),
                        step=float(msg.get('step', 20)), cells=cells)
        threading.Thread(target=work, daemon=True).start()

    def _cycle(self, s, msg):
        t = ws_calc.pick_place_cycle((float(msg['ax']), float(msg['ay'])), (float(msg['bx']), float(msg['by'])),
                                     float(msg.get('z', 110)), ovrd=float(msg.get('ovrd', 100)),
                                     spd=float(msg.get('spd', 500)))
        self._reply(s, 'cycle', t is not None, 'not reachable' if t is None else f'{t:.2f} s', seconds=t)

    # ---- state broadcast ---------------------------------------------------------------------
    def _broadcast_loop(self):
        while True:
            time.sleep(0.1)
            try:
                self._broadcast()
            except Exception:
                traceback.print_exc()

    def _broadcast(self):
        node = self.node
        q = node.arm_deg()
        state = {
            't': 'state', 'mode': node.mode, 'sim_kind': node.sim_kind, 'moveit': node.moveit,
            'joints': {k: v for k, v in node.joints.items()},
            'joints_age': round(time.monotonic() - node.joints_stamp, 2) if node.joints_stamp else None,
            'links': node.model.link_poses(node.joints) if node.model and node.joints else {},
            'tool': list(kin.fk(q)) if q else None, 'job': self.job,
            'speed': self.speed[self._mode_key()], 'speed_max': SPEED_CAP[self._mode_key()][1],
            'speed_warn': FAST_WARNING if node.mode == 'REAL' else None,
            'servo': self.servo_state, 'hold_required': node.mode == 'REAL',
        }
        with node.log_lock:
            log_total = len(node.log_lines)
            log_copy = list(node.log_lines)
        with self.lock:
            sessions = list(self.sessions.values())
            controller = self.controller
        for s in sessions:
            if not s.authed:
                continue
            if getattr(s, 'model_version', 0) != node.model_version:
                self._send_model(s)
            state['control'] = 'you' if controller == s.id else ('other' if controller else 'none')
            self._send(s, state)
            sent = self.log_sent.get(s.id, max(0, log_total - 50))
            if sent < log_total:
                self._send(s, {'t': 'log', 'items': log_copy[sent - log_total:]})
                self.log_sent[s.id] = log_total


def _password(node):
    given = node.declare_parameter('password', '').value
    if given:
        return given, 'from the password parameter'
    path = os.path.expanduser('~/.config/rv2aj_web/password')
    if os.path.isfile(path):
        with open(path) as f:
            return f.read().strip(), f'from {path}'
    os.makedirs(os.path.dirname(path), exist_ok=True)
    pw = secrets.token_urlsafe(9)
    fd = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(fd, 'w') as f:
        f.write(pw + '\n')
    return pw, f'new, saved in {path}'


def _lan_addresses():
    addrs = set()
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('10.255.255.255', 1))
        addrs.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    return sorted(addrs) or ['<this-pc-ip>']


def main():
    from ament_index_python.packages import get_package_share_directory
    rclpy.init()
    node = Twin()
    host = node.declare_parameter('host', '0.0.0.0').value
    port = node.declare_parameter('port', 8080).value
    password, source = _password(node)
    share = get_package_share_directory('rv2aj_web')
    app = TwinApp(node, password, os.path.join(share, 'static'),
                  {'rv2aj_description': get_package_share_directory('rv2aj_description')})
    server = WebServer(host, port, app)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    urls = ', '.join(f'http://{a}:{port}' for a in _lan_addresses())
    node.get_logger().info(f'RV-2AJ web twin on http://localhost:{port} and {urls} '
                           f'(password {source}: {password})')
    executor = MultiThreadedExecutor(num_threads=6)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
