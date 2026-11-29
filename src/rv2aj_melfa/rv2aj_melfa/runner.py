"""Check and play MELFA programs / position files on the RV-2AJ digital twin.

    ros2 run rv2aj_melfa melfa_run PROGRAM [MORE FILES ...] [--check] [--floor 0]

Files are read in order, so a position file can come before the program that uses it.

Without --check the program is played on the twin's arm and gripper controllers
(start rv2aj_moveit_config moveit.launch.py, or rv2aj_bringup sim.launch.py, first).
With --check nothing moves: you get the report and an RViz preview (MotionPlanning >
Planned Path, topic /display_planned_path).

The report lists, per program line: unreachable positions, joint-range violations,
straight lines that leave the workspace, collisions (if MoveIt is running) and the
estimated cycle time.

This tool does not drive the real robot: run the program on the CR1 controller and watch
it with rv2aj_driver in mirror mode. (--allow-real overrides the check, at your own risk.)
"""
import argparse
import math
import sys
import time

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory, GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, DisplayTrajectory, PlanningScene, RobotState, RobotTrajectory
from moveit_msgs.srv import ApplyPlanningScene, GetStateValidity
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from rv2aj_melfa import kinematics as kin
from rv2aj_melfa.parser import MelfaSyntaxError, parse_files
from rv2aj_melfa.planner import Issue, plan

ARM_JOINTS = ['j1', 'j2', 'j3', 'j5', 'j6']


def _duration(t):
    return Duration(sec=int(t), nanosec=int((t - int(t)) * 1e9))


class Runner(Node):
    def __init__(self):
        super().__init__('melfa_run')
        self.joints = {}
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.joints.update(zip(m.name, m.position)), 10)
        self.validity = self.create_client(GetStateValidity, '/check_state_validity')
        self.scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.arm = ActionClient(self, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
        self.gripper = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.preview = self.create_publisher(DisplayTrajectory, '/display_planned_path', latched)

    def wait(self, future, timeout=60.0):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError('timed out')
        return future.result()

    def current_joints(self, timeout=3.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not all(j in self.joints for j in ARM_JOINTS):
            rclpy.spin_once(self, timeout_sec=0.1)
        if all(j in self.joints for j in ARM_JOINTS):
            return [math.degrees(self.joints[j]) for j in ARM_JOINTS], True
        return [0.0] * 5, False

    # ---- checks ------------------------------------------------------------------------
    def add_floor(self, z_mm):
        floor = CollisionObject(id='melfa_floor', operation=CollisionObject.ADD)
        floor.header.frame_id = 'base_link'
        floor.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[2.0, 2.0, 0.02])]
        p = Pose()
        p.position.z, p.orientation.w = z_mm / 1000.0 - 0.0105, 1.0   # top surface at z_mm - 0.5 mm
        floor.primitive_poses = [p]
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [floor]
        self.wait(self.scene.call_async(ApplyPlanningScene.Request(scene=scene)))

    def collisions(self, segments, every=3):
        issues = []
        for seg in segments:
            if seg.kind != 'move':
                continue
            pts = seg.waypoints
            for i, (q, _t) in enumerate(pts):
                if i % every and i != len(pts) - 1:
                    continue
                state = RobotState(joint_state=JointState(name=ARM_JOINTS, position=[math.radians(v) for v in q]),
                                   is_diff=True)
                res = self.wait(self.validity.call_async(GetStateValidity.Request(group_name='arm',
                                                                                  robot_state=state)))
                if not res.valid:
                    pairs = sorted({tuple(sorted((c.contact_body_1, c.contact_body_2))) for c in res.contacts})
                    issues.append(Issue(seg.line, seg.text, f'collision {pairs} at {100 * (i + 1) / len(pts):.0f}% '
                                        'of the move', 'error', seg.where))
                    break
        return issues

    def publish_preview(self, start_q, segments):
        traj = JointTrajectory(joint_names=ARM_JOINTS)
        t0 = 0.0
        traj.points.append(JointTrajectoryPoint(positions=[math.radians(v) for v in start_q],
                                                time_from_start=_duration(0.0)))
        for seg in segments:
            if seg.kind == 'move':
                for q, t in seg.waypoints:
                    traj.points.append(JointTrajectoryPoint(positions=[math.radians(v) for v in q],
                                                            time_from_start=_duration(t0 + t)))
            t0 += seg.duration
        msg = DisplayTrajectory(model_id='rv2aj')
        msg.trajectory_start = RobotState(joint_state=JointState(
            name=ARM_JOINTS, position=[math.radians(v) for v in start_q]))
        msg.trajectory = [RobotTrajectory(joint_trajectory=traj)]
        self.preview.publish(msg)

    # ---- playing -----------------------------------------------------------------------
    def play(self, segments, open_position):
        for seg in segments:
            self.get_logger().info(f'line {seg.where}: {seg.text}')
            if seg.kind == 'move':
                if seg.duration < 1e-3:
                    continue
                goal = FollowJointTrajectory.Goal()
                goal.trajectory.joint_names = ARM_JOINTS
                goal.trajectory.points = [
                    JointTrajectoryPoint(positions=[math.radians(v) for v in q], time_from_start=_duration(t))
                    for q, t in seg.waypoints]
                self._run(self.arm, goal, seg.duration + 30.0)
            elif seg.kind == 'hand':
                goal = GripperCommand.Goal()
                goal.command.position = 0.0 if seg.close else open_position
                goal.command.max_effort = 20.0
                self._run(self.gripper, goal, 15.0)
            elif seg.kind == 'wait':
                time.sleep(seg.duration)

    def _run(self, client, goal, timeout):
        handle = self.wait(client.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError(f'{client._action_name} rejected the command')
        result = self.wait(handle.get_result_async(), timeout).result
        code = getattr(result, 'error_code', 0)
        if code != 0:
            raise RuntimeError(f'{client._action_name} failed with error code {code}')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('files', nargs='+', help='MELFA program / position files, read in order')
    ap.add_argument('--check', action='store_true', help='only check and preview, do not move')
    ap.add_argument('--start', choices=['current', 'home'], default='current',
                    help='plan from the robot\'s current joints (default) or from all-zero')
    ap.add_argument('--floor', type=float, metavar='Z_MM',
                    help='add a floor / table top at this height (mm, base frame) to the collision check')
    ap.add_argument('--spd', type=float, default=200.0, help='MVS speed when the program sets no SPD (mm/s)')
    ap.add_argument('--gripper-open', type=float, default=0.012, help='finger opening for HOPEN (m)')
    ap.add_argument('--force', action='store_true', help='play even if the check found errors')
    ap.add_argument('--allow-real', action='store_true', help='allow playing while rv2aj_driver is running')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    try:
        program = parse_files(args.files)
    except (MelfaSyntaxError, OSError) as exc:
        print(f'error: {exc}', file=sys.stderr)
        sys.exit(2)

    rclpy.init()
    node = Runner()
    code = 0
    try:
        if args.start == 'current':
            start, live = node.current_joints()
            if not live:
                print('note: no /joint_states received, planning from the all-zero pose')
        else:
            start, live = [0.0] * 5, False

        segments, issues = plan(program, start, default_spd=args.spd)
        if node.validity.wait_for_service(timeout_sec=10.0):
            if args.floor is not None:
                node.add_floor(args.floor)
            issues += node.collisions(segments)
            collision_note = 'checked with MoveIt' + (f' (floor at {args.floor:g} mm)' if args.floor is not None else '')
        else:
            collision_note = 'NOT checked (MoveIt is not running)'

        print(f'\n{len(program.positions) + len(program.joints)} positions, '
              f'{sum(s.kind == "move" for s in segments)} moves, start '
              f'{"from the robot" if live else "from all-zero"} '
              f'({", ".join(f"{v:.1f}" for v in start)} deg). Collisions: {collision_note}.')
        for issue in sorted(issues, key=lambda i: i.line):
            print(f'  {issue.severity.upper():7s} line {issue.where or issue.line:>9s}  {issue.text:34.34s}  {issue.message}')
        errors = [i for i in issues if i.severity == 'error']
        total = sum(s.duration for s in segments)
        print(f'Estimated cycle time: {total:.1f} s (no acceleration ramps: the real robot will be slower).')
        print('No problems found.' if not issues else f'{len(errors)} error(s), {len(issues) - len(errors)} warning(s).')
        node.publish_preview(start, segments)
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.05)

        if args.check:
            code = 1 if errors else 0
        elif errors and not args.force:
            print('Not playing because of the errors above (use --force to play the valid parts).')
            code = 1
        elif 'rv2aj_driver' in node.get_node_names() and not args.allow_real:
            print('rv2aj_driver is running: refusing to play on the real robot. Run the program on the '
                  'controller and watch it in mirror mode instead.')
            code = 1
        else:
            if not node.arm.wait_for_server(timeout_sec=10.0):
                raise RuntimeError('no arm_controller: start the simulation first')
            node.gripper.wait_for_server(timeout_sec=5.0)
            node.play(segments, args.gripper_open)
            print('Program finished.')
    except RuntimeError as exc:
        print(f'error: {exc}', file=sys.stderr)
        code = 1
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
