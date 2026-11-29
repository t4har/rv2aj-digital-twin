#!/usr/bin/env python3
"""Pick-and-place demo for the RV-2AJ twin with the generic gripper.

Needs MoveIt running:   ros2 launch rv2aj_moveit_config moveit.launch.py   (hardware:=gz / real also work)
Then:                   ros2 run rv2aj_moveit_config pick_place_demo.py
                        ros2 run rv2aj_moveit_config pick_place_demo.py --pick 0.25 0.0 --place 0.10 0.25

It adds a table and a small cylinder to MoveIt's planning scene (not to Gazebo), then:
open gripper, move above the part, descend in a straight line, close, attach, lift,
move above the place spot, descend, open, detach, retreat, go home.
Tool always points down (the 5-axis arm can do that at any reachable point).
"""
import argparse
import math
import sys
import time

import rclpy
from control_msgs.action import GripperCommand
from geometry_msgs.msg import Pose
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
                             MotionPlanRequest, MoveItErrorCodes, PlanningOptions, PlanningScene, RobotState)
from moveit_msgs.msg import RobotTrajectory
from moveit_msgs.msg import PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from tf2_ros import Buffer, TransformListener

FRAME = 'base_link'
PART_RADIUS, PART_HEIGHT = 0.008, 0.030      # 16 mm: 4 mm clearance per side in the open gripper
TABLE_TOP = -0.001                             # just below the robot's mounting face
PART_BOTTOM = TABLE_TOP + 0.001                # 1 mm air gap: MoveIt counts resting contact as a collision
RELEASE_HEIGHT = 0.003                         # let go of the part this far above where it was picked
FINGER_LINKS = ['gripper_finger_left', 'gripper_finger_right', 'gripper_base']
ARM_JOINTS = ['j1', 'j2', 'j3', 'j5', 'j6']
L1, L2, L3, L4 = 0.300, 0.250, 0.160, 0.072   # RV-2AJ link lengths (m)
LIMITS = [(-150, 150), (-60, 120), (-110, 120), (-90, 90), (-200, 200)]


def ik_tool_down(x, y, z, j6):
    """Closed-form IK with the tool pointing straight down (radians), elbow up.
    Same solution as the MELFA controller (checked against a real JPOSF/PPOSF pair)."""
    r = math.hypot(x, y)
    zw = z + L4 - L1                          # wrist centre relative to the shoulder
    d = (r * r + zw * zw - L2 * L2 - L3 * L3) / (2 * L2 * L3)
    if abs(d) > 1:
        raise RuntimeError(f'({x:.3f}, {y:.3f}, {z:.3f}) is out of reach')
    j3 = math.acos(d)
    j2 = math.atan2(r, zw) - math.atan2(L3 * math.sin(j3), L2 + L3 * math.cos(j3))
    q = [math.atan2(y, x), j2, j3, math.pi - j2 - j3, j6]
    for v, (lo, hi), name in zip(q, LIMITS, ARM_JOINTS):
        if not math.radians(lo) <= v <= math.radians(hi):
            raise RuntimeError(f'{name} would be {math.degrees(v):.1f} deg, outside its range')
    return q


class Demo(Node):
    def __init__(self, speed):
        super().__init__('rv2aj_pick_place_demo')
        self.speed = speed
        self.move = ActionClient(self, MoveGroup, '/move_action')
        self.execute = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.gripper = ActionClient(self, GripperCommand, '/gripper_controller/gripper_cmd')
        self.scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')
        self.get_scene = self.create_client(GetPlanningScene, '/get_planning_scene')
        self.validity = self.create_client(GetStateValidity, '/check_state_validity')
        self.joints = {}
        self.create_subscription(JointState, '/joint_states',
                                 lambda m: self.joints.update(zip(m.name, m.position)), 10)
        self.tf = Buffer()
        TransformListener(self.tf, self)

    # ---- helpers -----------------------------------------------------------------------
    def wait(self, future, timeout=60.0):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise RuntimeError('timed out waiting for MoveIt / controller')
        return future.result()

    def run_action(self, client, goal, timeout=120.0):
        handle = self.wait(client.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError(f'{client._action_name} rejected the goal')
        return self.wait(handle.get_result_async(), timeout).result

    def tcp_offset(self):
        """Distance from tool0 to the gripper's tcp along the tool axis."""
        end = time.monotonic() + 5.0
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            try:
                return self.tf.lookup_transform('tool0', 'tcp', rclpy.time.Time()).transform.translation.z
            except Exception:
                pass
        raise RuntimeError('no tool0 -> tcp transform: is the gripper in the robot description?')

    def apply(self, scene):
        scene.is_diff = True
        scene.robot_state.is_diff = True
        res = self.wait(self.scene.call_async(ApplyPlanningScene.Request(scene=scene)))
        if not res.success:
            raise RuntimeError('planning scene update failed')

    # ---- scene -------------------------------------------------------------------------
    def add_world(self, pick_xy):
        table = CollisionObject(id='table', operation=CollisionObject.ADD)
        table.header.frame_id = FRAME
        table.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[0.9, 0.9, 0.02])]
        p = Pose()
        p.position.x, p.position.z, p.orientation.w = 0.15, TABLE_TOP - 0.01, 1.0
        table.primitive_poses = [p]

        part = CollisionObject(id='part', operation=CollisionObject.ADD)
        part.header.frame_id = FRAME
        part.primitives = [SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[PART_HEIGHT, PART_RADIUS])]
        q = Pose()
        q.position.x, q.position.y, q.position.z = pick_xy[0], pick_xy[1], PART_BOTTOM + PART_HEIGHT / 2
        q.orientation.w = 1.0
        part.primitive_poses = [q]

        # a part left attached by an interrupted run: drop it first
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS
        current = self.wait(self.get_scene.call_async(req)).scene
        if any(a.object.id == 'part' for a in current.robot_state.attached_collision_objects):
            stale = PlanningScene()
            stale.robot_state.attached_collision_objects = [AttachedCollisionObject(
                link_name='tcp', object=CollisionObject(id='part', operation=CollisionObject.REMOVE))]
            self.apply(stale)
            remove = PlanningScene()
            remove.world.collision_objects = [CollisionObject(id='part', operation=CollisionObject.REMOVE)]
            self.apply(remove)
        scene = PlanningScene()
        scene.world.collision_objects = [table, part]
        self.apply(scene)

    def attach(self, attach):
        obj = AttachedCollisionObject(link_name='tcp', touch_links=FINGER_LINKS)
        obj.object.id = 'part'
        obj.object.header.frame_id = 'tcp'
        scene = PlanningScene()
        if attach:
            obj.object.operation = CollisionObject.ADD  # no shapes: MoveIt moves the world object onto the robot
            scene.robot_state.attached_collision_objects = [obj]
        else:
            obj.object.operation = CollisionObject.REMOVE  # detach: object returns to the world
            scene.robot_state.attached_collision_objects = [obj]
        self.apply(scene)

    # ---- motion ------------------------------------------------------------------------
    def move_tool_above(self, x, y, z_tool0):
        """Plan (collision-free) to the tool pointing down at x, y, z_tool0. The goal joints come
        from the closed-form IK, which is deterministic (a sampled orientation goal is flaky
        with position-only IK on a 5-axis arm)."""
        rclpy.spin_once(self, timeout_sec=0.1)
        q = ik_tool_down(x, y, z_tool0, self.joints.get('j6', 0.0))
        self.move_named(dict(zip(ARM_JOINTS, q)), f'above ({x:.3f}, {y:.3f})')

    def move_named(self, joints, what='home'):
        c = Constraints()
        for name, value in joints.items():
            c.joint_constraints.append(JointConstraint(joint_name=name, position=value, tolerance_above=1e-3,
                                                       tolerance_below=1e-3, weight=1.0))
        self._plan_and_go(c, what)

    def _plan_and_go(self, constraints, what):
        req = MotionPlanRequest(group_name='arm', num_planning_attempts=5, allowed_planning_time=5.0,
                                max_velocity_scaling_factor=self.speed, max_acceleration_scaling_factor=self.speed)
        req.goal_constraints = [constraints]
        result = self.run_action(self.move, MoveGroup.Goal(request=req, planning_options=PlanningOptions()))
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'could not move {what} (MoveIt error {result.error_code.val})')
        self.get_logger().info(f'moved {what}')

    def straight(self, xy, dz, what, speed=0.02):
        """Straight vertical tool move by dz metres along the vertical line through xy (the
        intended spot, not where the controller happened to stop), tool kept pointing down.
        Joint path from closed-form IK, collision-checked by MoveIt, executed by MoveIt."""
        rclpy.spin_once(self, timeout_sec=0.1)
        now = self.tf.lookup_transform(FRAME, 'tool0', rclpy.time.Time()).transform.translation
        now.x, now.y = xy
        q_now = [self.joints[j] for j in ARM_JOINTS]
        steps = max(2, int(abs(dz) / 0.002))
        duration = abs(dz) / (speed * self.speed / 0.3)
        traj = JointTrajectory(joint_names=ARM_JOINTS)
        for i in range(steps + 1):
            s = i / steps
            q = q_now if i == 0 else ik_tool_down(now.x, now.y, now.z + s * dz, q_now[4])
            if i % 5 == 0 or i == steps:
                state = RobotState(joint_state=JointState(name=ARM_JOINTS, position=q), is_diff=True)
                res = self.wait(self.validity.call_async(GetStateValidity.Request(
                    group_name='arm', robot_state=state)))
                if not res.valid:
                    hits = sorted({(c.contact_body_1, c.contact_body_2) for c in res.contacts})
                    raise RuntimeError(f'straight move {what} would collide at {s * 100:.0f}%: {hits}')
            t = s * duration
            traj.points.append(JointTrajectoryPoint(
                positions=q, time_from_start=rclpy.duration.Duration(seconds=t).to_msg()))
        result = self.run_action(self.execute, ExecuteTrajectory.Goal(
            trajectory=RobotTrajectory(joint_trajectory=traj)))
        if result.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'straight move {what} failed (error {result.error_code.val})')
        self.get_logger().info(f'{what}: {dz * 1000:+.0f} mm')

    def grip(self, close):
        target = 0.0 if close else 0.012
        goal = GripperCommand.Goal()
        goal.command.position = target
        goal.command.max_effort = 20.0
        self.run_action(self.gripper, goal, timeout=10.0)
        # wait until the joint states show it (the real driver reports the hand a moment later)
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            # both fingers (the second one is only published in simulation; in Gazebo it lags a little)
            fingers = [(self.joints.get('gripper_finger_joint'), target)]
            if 'gripper_finger_right_joint' in self.joints:
                fingers.append((-self.joints['gripper_finger_right_joint'], target))
            if all(pos is not None and (abs(pos - goal) < 0.001 or (close and pos < 0.011))
                   for pos, goal in fingers):
                break
        self.get_logger().info('gripper ' + ('closed' if close else 'opened'))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--pick', nargs=2, type=float, default=[0.25, 0.0], metavar=('X', 'Y'))
    ap.add_argument('--place', nargs=2, type=float, default=[0.10, 0.25], metavar=('X', 'Y'))
    ap.add_argument('--clearance', type=float, default=0.06, help='approach height above the grasp (m)')
    ap.add_argument('--speed', type=float, default=0.3, help='velocity/acceleration scaling 0..1')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    rclpy.init()
    demo = Demo(args.speed)
    try:
        for client in (demo.move, demo.execute, demo.gripper):
            if not client.wait_for_server(timeout_sec=15.0):
                raise RuntimeError(f'{client._action_name} not available: start moveit.launch.py first')
        for srv in (demo.scene, demo.get_scene, demo.validity):
            if not srv.wait_for_service(timeout_sec=15.0):
                raise RuntimeError(f'{srv.srv_name} not available: start moveit.launch.py first')

        offset = demo.tcp_offset()
        grasp_z = PART_BOTTOM + PART_HEIGHT * 2 / 3 + offset    # tool0 height when grasping
        above_z = grasp_z + args.clearance
        demo.get_logger().info(f'tcp is {offset * 1000:.0f} mm from the flange')

        demo.add_world(args.pick)
        demo.grip(close=False)
        demo.move_tool_above(*args.pick, above_z)
        demo.straight(args.pick, -args.clearance, 'approach')
        demo.grip(close=True)
        demo.attach(True)
        demo.straight(args.pick, args.clearance, 'lift')
        demo.move_tool_above(*args.place, above_z)
        demo.straight(args.place, -(args.clearance - RELEASE_HEIGHT), 'lower')
        demo.grip(close=False)
        demo.attach(False)
        demo.straight(args.place, args.clearance - RELEASE_HEIGHT, 'retreat')
        demo.move_named({'j1': 0.0, 'j2': 0.0, 'j3': 0.0, 'j5': 0.0, 'j6': 0.0})
        demo.get_logger().info('Pick and place done')
        code = 0
    except RuntimeError as exc:
        demo.get_logger().error(str(exc))
        code = 1
    demo.destroy_node()
    rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
