"""ROS 2 driver for the real RV-2AJ (CR1 controller over RS-232).

mode:=mirror  (default) read-only: polls the joints and publishes /joint_states, so the twin
              follows the real robot. Never takes operation rights, never moves anything.
mode:=command also provides arm_controller/follow_joint_trajectory (the action MoveIt uses)
              and services for servo power, alarm reset and the gripper.

A trajectory that is straight in joint space runs as one MOV (no stops). Other trajectories run
as MOVs through selected waypoints (the robot stops briefly at each). The JOVRD speed override
follows the planned timing, capped at max_speed_percent.
"""
import math
import threading
import time

import rclpy
from rclpy._rclpy_pybind11 import RCLError
from rclpy.executors import ExternalShutdownException
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import PointStamped
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectoryPoint

from rv2aj_driver.melfa_protocol import MelfaClient, MelfaError, MelfaProtocolError
from rv2aj_driver.trajectory import (move_duration, out_of_limits, override_for_move, select_waypoints,
                                     straight_path_deviation)

R = FollowJointTrajectory.Result


class MelfaDriver(Node):
    def __init__(self):
        super().__init__('rv2aj_driver')
        p = self.declare_parameter
        self.port = p('port', '/dev/ttyUSB0').value
        self.baudrate = p('baudrate', 9600).value
        self.parity = p('parity', 'E').value
        self.stopbits = p('stopbits', 1).value
        self.reply_timeout = p('reply_timeout', 1.0).value
        self.mode = p('mode', 'mirror').value
        self.poll_rate = p('poll_rate', 10.0).value
        self.cartesian_every = p('cartesian_every', 0).value
        self.max_speed_percent = p('max_speed_percent', 100.0).value
        self.single_move_tolerance_deg = p('single_move_tolerance_deg', 2.0).value
        self.goal_tolerance_deg = p('goal_tolerance_deg', 0.2).value
        self.max_waypoint_step_deg = p('max_waypoint_step_deg', 15.0).value
        self.position_variable = p('position_variable', 'JCOSIROP').value
        self.servo_on_start = p('servo_on_start', True).value
        self.servo_off_on_exit = p('servo_off_on_exit', False).value
        self.joint_names = list(p('joint_names', ['j1', 'j2', 'j3', 'j5', 'j6']).value)
        self.frame_id = p('base_frame', 'base_link').value
        action_name = p('action_name', 'arm_controller/follow_joint_trajectory').value
        # Gripper: a pneumatic hand is open/closed only (HOPEN/HCLOSE); its joint state is the last command.
        self.gripper_joint = p('gripper_joint', 'gripper_finger_joint').value       # '' = no gripper
        self.gripper_open_position = p('gripper_open_position', 0.012).value       # m per finger
        self.gripper_time = p('gripper_time', 0.5).value                           # s to open/close
        self.hand_number = p('hand_number', 1).value
        self.gripper_position = self.gripper_open_position if p('gripper_initially_open', True).value else 0.0
        gripper_action = p('gripper_action_name', 'gripper_controller/gripper_cmd').value
        if self.mode not in ('mirror', 'command'):
            raise ValueError(f"mode must be 'mirror' or 'command', got '{self.mode}'")

        self.serial_lock = threading.Lock()
        self.client = None
        self.q_deg = None            # latest joint angles from the robot
        self.alarm_reported = False  # alarm state last reported in the log
        self.q_stamp = 0.0
        self.override = None
        self.busy = False
        self.running = True

        self.js_pub = self.create_publisher(JointState, 'joint_states', 10)
        self.tool_pub = self.create_publisher(PointStamped, '~/tool_position', 10)

        if self.mode == 'command':
            group = ReentrantCallbackGroup()
            self.action = ActionServer(
                self, FollowJointTrajectory, action_name, execute_callback=self._execute,
                goal_callback=self._on_goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
                callback_group=group)
            self.create_service(Trigger, '~/reset_alarm', self._srv_reset_alarm, callback_group=group)
            self.create_service(SetBool, '~/servo', self._srv_servo, callback_group=group)
            self.create_service(SetBool, '~/gripper', self._srv_gripper, callback_group=group)
            if self.gripper_joint:
                self.gripper_action = ActionServer(
                    self, GripperCommand, gripper_action, execute_callback=self._execute_gripper,
                    cancel_callback=lambda _: CancelResponse.REJECT, callback_group=group)

        self.poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self.poll_thread.start()
        self.get_logger().info(f'{self.mode} mode on {self.port} ({self.baudrate} baud, parity {self.parity})')

    # ---- connection --------------------------------------------------------------------
    def _connect(self):
        client = MelfaClient(self.port, self.baudrate, self.parity, self.stopbits, self.reply_timeout)
        try:
            client.open_session()
            if self.mode == 'command':
                client.take_control()
                if self.servo_on_start:
                    client.servo(True)
            q = client.read_joints()
        except Exception:
            client.close()
            raise
        self.client = client
        self.override = None
        self.get_logger().info('Connected. Joints (deg): ' + ', '.join(f'{v:.2f}' for v in q))

    def _disconnect(self):
        if self.client is None:
            return
        try:
            if self.mode == 'command':
                if self.servo_off_on_exit:
                    self.client.servo(False)
                self.client.release_control()
        except Exception as exc:
            self.get_logger().warn(f'Error while releasing the controller: {exc}')
        self.client.close()
        self.client = None

    # ---- polling -----------------------------------------------------------------------
    def _poll_loop(self):
        period = 1.0 / max(self.poll_rate, 0.1)
        count = 0
        prev = None
        while self.running and rclpy.ok(context=self.context):
            start = time.monotonic()
            try:
                with self.serial_lock:
                    if self.client is None:
                        self._connect()
                    q = self.client.read_joints()
                    xyz = None
                    if self.cartesian_every and count % self.cartesian_every == 0:
                        xyz = self.client.read_cartesian()
                if self.client.alarm != self.alarm_reported:
                    self.alarm_reported = self.client.alarm
                    if self.client.alarm:
                        self.get_logger().warn('The controller reports an alarm. Read the code on its display, '
                                               'fix the cause, then reset it (RESET button or ~/reset_alarm).')
                    else:
                        self.get_logger().info('Controller alarm cleared.')
                now = time.monotonic()
                self.q_deg, self.q_stamp = q, now
                self._publish_joints(q, prev, now)
                prev = (q, now)
                if xyz is not None:
                    self._publish_tool(xyz)
                count += 1
            except RCLError:
                break   # ROS is shutting down (Ctrl+C): stop polling quietly
            except Exception as exc:  # serial, termios, protocol errors: keep retrying, never die
                if not self.running:
                    break
                self.get_logger().error(f'Robot communication failed ({type(exc).__name__}: {exc}). '
                                        'Retrying in 2 s.', throttle_duration_sec=10.0)
                with self.serial_lock:
                    if self.client is not None:
                        self.client.close()
                        self.client = None
                prev = None
                for _ in range(20):          # 2 s, but react quickly to shutdown
                    if not self.running:
                        break
                    time.sleep(0.1)
                continue
            time.sleep(max(0.0, period - (time.monotonic() - start)))

    def _publish_joints(self, q, prev, now):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(self.joint_names)
        msg.position = [math.radians(v) for v in q]
        if prev is not None and now > prev[1]:
            msg.velocity = [math.radians(a - b) / (now - prev[1]) for a, b in zip(q, prev[0])]
        if self.gripper_joint:
            msg.name.append(self.gripper_joint)
            msg.position.append(self.gripper_position)
            if msg.velocity:
                msg.velocity.append(0.0)
        self.js_pub.publish(msg)

    def _publish_tool(self, xyzab):
        msg = PointStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.point.x, msg.point.y, msg.point.z = (v / 1000.0 for v in xyzab[:3])
        self.tool_pub.publish(msg)

    # ---- trajectory execution ----------------------------------------------------------
    def _on_goal(self, goal):
        names = list(goal.trajectory.joint_names)
        if self.client is None or self.q_deg is None:
            self.get_logger().error('Rejecting trajectory: not connected to the robot')
            return GoalResponse.REJECT
        if self.busy:
            self.get_logger().error('Rejecting trajectory: already executing one')
            return GoalResponse.REJECT
        if sorted(names) != sorted(self.joint_names) or not goal.trajectory.points:
            self.get_logger().error(f'Rejecting trajectory: joints {names} != {self.joint_names}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _execute(self, goal_handle):
        self.busy = True
        try:
            return self._run_trajectory(goal_handle)
        finally:
            self.busy = False

    def _result(self, code, text):
        # rclpy refuses one call site logging at different severities, so keep two call sites
        if code == R.SUCCESSFUL:
            self.get_logger().info(text)
        else:
            self.get_logger().error(text)
        return R(error_code=code, error_string=text)

    def _run_trajectory(self, goal_handle):
        traj = goal_handle.request.trajectory
        order = [list(traj.joint_names).index(n) for n in self.joint_names]
        positions = [[math.degrees(pt.positions[i]) for i in order] for pt in traj.points]
        times = [pt.time_from_start.sec + pt.time_from_start.nanosec * 1e-9 for pt in traj.points]
        for q in positions:
            bad = out_of_limits(q)
            if bad is not None:
                goal_handle.abort()
                return self._result(R.INVALID_GOAL, f'{self.joint_names[bad]} target {q[bad]:.2f} deg '
                                    'is outside the joint range')

        deviation = straight_path_deviation(positions)
        if deviation <= self.single_move_tolerance_deg:
            waypoints = [(positions[-1], times[-1])]
            self.get_logger().info(f'Executing {len(traj.points)} trajectory points as 1 MOV '
                                   f'(straight in joint space within {deviation:.2f} deg)')
        else:
            waypoints = select_waypoints(positions, times, self.max_waypoint_step_deg)
            self.get_logger().info(f'Executing {len(traj.points)} trajectory points as {len(waypoints)} MOVs '
                                   f'(the path curves {deviation:.1f} deg away from a straight joint move)')
        prev_q, prev_t = list(self.q_deg), 0.0
        for target, t in waypoints:
            percent = override_for_move(prev_q, target, t - prev_t, self.max_speed_percent)
            try:
                with self.serial_lock:
                    if percent != self.override:
                        self.client.set_joint_override(percent)
                        self.override = percent
                    self.client.move_joints(target, self.position_variable)
            except (MelfaError, MelfaProtocolError, OSError, AttributeError) as exc:
                goal_handle.abort()
                return self._result(R.PATH_TOLERANCE_VIOLATED, f'Robot refused the move: {exc}')

            deadline = time.monotonic() + 2.0 * move_duration(prev_q, target, percent) + 3.0
            sent_at = time.monotonic()
            while True:
                time.sleep(0.05)
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return self._result(R.SUCCESSFUL, 'Trajectory cancelled: the robot finishes the '
                                        'current MOV and stops there')
                q = self.q_deg
                err = [a - b for a, b in zip(target, q)]
                self._feedback(goal_handle, traj.joint_names, order, q, target)
                if self.q_stamp > sent_at and max(abs(e) for e in err) <= self.goal_tolerance_deg:
                    break
                if time.monotonic() > deadline:
                    goal_handle.abort()
                    return self._result(R.GOAL_TOLERANCE_VIOLATED,
                                        'Robot did not reach the waypoint in time (alarm, E-stop or '
                                        'pendant override?). Errors (deg): ' +
                                        ', '.join(f'{e:.2f}' for e in err))
            prev_q, prev_t = target, t

        goal_handle.succeed()
        return self._result(R.SUCCESSFUL, 'Trajectory done')

    def _feedback(self, goal_handle, names, order, q, target):
        fb = FollowJointTrajectory.Feedback()
        fb.joint_names = self.joint_names
        fb.actual = JointTrajectoryPoint(positions=[math.radians(v) for v in q])
        fb.desired = JointTrajectoryPoint(positions=[math.radians(v) for v in target])
        fb.error = JointTrajectoryPoint(positions=[math.radians(a - b) for a, b in zip(target, q)])
        goal_handle.publish_feedback(fb)

    # ---- gripper ------------------------------------------------------------------------
    def _execute_gripper(self, goal_handle):
        target = goal_handle.request.command.position
        close = target < self.gripper_open_position / 2.0
        ok, text = self._call(lambda c: c.hand(close, self.hand_number),
                              'gripper closed' if close else 'gripper opened')
        result = GripperCommand.Result()
        if not ok:
            self.get_logger().error(f'Gripper command failed: {text}')
            result.position = self.gripper_position
            goal_handle.abort()
            return result
        time.sleep(self.gripper_time)          # no sensor on a pneumatic hand: wait, then assume done
        self.gripper_position = 0.0 if close else self.gripper_open_position
        result.position = self.gripper_position
        result.reached_goal = True
        goal_handle.succeed()
        self.get_logger().info(text)
        return result

    # ---- services ----------------------------------------------------------------------
    def _call(self, fn, ok_text):
        try:
            with self.serial_lock:
                if self.client is None:
                    return False, 'not connected'
                fn(self.client)
            return True, ok_text
        except (MelfaError, MelfaProtocolError, OSError) as exc:
            return False, str(exc)

    def _srv_reset_alarm(self, _req, res):
        res.success, res.message = self._call(lambda c: c.reset_alarm(), 'alarm reset')
        return res

    def _srv_servo(self, req, res):
        res.success, res.message = self._call(lambda c: c.servo(req.data),
                                              'servo on' if req.data else 'servo off')
        return res

    def _srv_gripper(self, req, res):
        res.success, res.message = self._call(lambda c: c.hand(req.data, self.hand_number),
                                              'gripper closed' if req.data else 'gripper opened')
        if res.success:
            self.gripper_position = 0.0 if req.data else self.gripper_open_position
        return res

    def shutdown(self):
        """Stop polling and release the controller. Survives a second Ctrl+C so that
        operation rights are always handed back (CNTLOFF)."""
        self.running = False
        for _ in range(2):
            try:
                self.poll_thread.join(timeout=3.0)
                break
            except KeyboardInterrupt:
                continue
        for _ in range(2):
            try:
                acquired = self.serial_lock.acquire(timeout=3.0)
                try:
                    self._disconnect()
                finally:
                    if acquired:
                        self.serial_lock.release()
                break
            except KeyboardInterrupt:
                continue


def main():
    rclpy.init()
    node = MelfaDriver()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.shutdown()   # stops polling, releases operation rights (CNTLOFF)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
