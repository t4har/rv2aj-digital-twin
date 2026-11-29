#!/usr/bin/env python3
"""Plan and execute a move of the RV-2AJ tool (tool0) to a point, using MoveIt.

    ros2 run rv2aj_moveit_config move_to_point.py 0.25 0.0 0.45          # x y z in metres (base frame)
    ros2 run rv2aj_moveit_config move_to_point.py 0.25 0.0 0.45 --down   # also keep the tool pointing down
    ros2 run rv2aj_moveit_config move_to_point.py --named ready          # a pose from the SRDF (home, ready)
    ros2 run rv2aj_moveit_config move_to_point.py ... --plan-only

The arm has 5 axes, so by default only the position is constrained. --down adds a loose
orientation constraint (tool z pointing down, any rotation about it), which a 5-axis arm can meet.
"""
import argparse
import sys

import rclpy
from geometry_msgs.msg import Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, JointConstraint, MotionPlanRequest,
                             MoveItErrorCodes, OrientationConstraint, PlanningOptions, PositionConstraint)
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

GROUP, TIP, FRAME = 'arm', 'tool0', 'base_link'
NAMED = {  # must match config/rv2aj.srdf
    'home': [0.0, 0.0, 0.0, 0.0, 0.0],
    'ready': [0.0, 0.369835, 1.270254, 1.501504, 0.0],
}
JOINTS = ['j1', 'j2', 'j3', 'j5', 'j6']


def point_goal(x, y, z, down, tolerance):
    c = Constraints(name='tool_point')
    pc = PositionConstraint(link_name=TIP, weight=1.0)
    pc.header.frame_id = FRAME
    sphere = SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[tolerance])
    centre = Pose()
    centre.position.x, centre.position.y, centre.position.z = x, y, z
    centre.orientation.w = 1.0
    pc.constraint_region = BoundingVolume(primitives=[sphere], primitive_poses=[centre])
    c.position_constraints.append(pc)
    if down:
        oc = OrientationConstraint(link_name=TIP, weight=1.0)
        oc.header.frame_id = FRAME
        oc.orientation = Quaternion(x=1.0, y=0.0, z=0.0, w=0.0)  # tool z axis pointing down
        oc.absolute_x_axis_tolerance = 0.02
        oc.absolute_y_axis_tolerance = 0.02
        oc.absolute_z_axis_tolerance = 3.15  # any rotation about the tool axis
        c.orientation_constraints.append(oc)
    return c


def joint_goal(values):
    c = Constraints(name='joint_target')
    for name, value in zip(JOINTS, values):
        c.joint_constraints.append(JointConstraint(joint_name=name, position=value,
                                                   tolerance_above=1e-3, tolerance_below=1e-3, weight=1.0))
    return c


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('xyz', nargs='*', type=float, help='target x y z in metres')
    ap.add_argument('--named', choices=sorted(NAMED), help='go to a named pose instead')
    ap.add_argument('--down', action='store_true', help='keep the tool pointing straight down')
    ap.add_argument('--tolerance', type=float, default=0.001, help='position tolerance in metres')
    ap.add_argument('--speed', type=float, default=0.3, help='velocity/acceleration scaling 0..1')
    ap.add_argument('--plan-only', action='store_true')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if not args.named and len(args.xyz) != 3:
        ap.error('give x y z, or --named')

    rclpy.init()
    node = Node('rv2aj_move_to_point')
    client = ActionClient(node, MoveGroup, '/move_action')
    if not client.wait_for_server(timeout_sec=15.0):
        node.get_logger().error('move_group is not running. Start moveit.launch.py first.')
        sys.exit(1)

    req = MotionPlanRequest(group_name=GROUP, num_planning_attempts=5, allowed_planning_time=5.0,
                            max_velocity_scaling_factor=args.speed,
                            max_acceleration_scaling_factor=args.speed)
    req.goal_constraints.append(joint_goal(NAMED[args.named]) if args.named
                                else point_goal(*args.xyz, args.down, args.tolerance))
    goal = MoveGroup.Goal(request=req, planning_options=PlanningOptions(plan_only=args.plan_only))

    send = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send)
    if not send.result().accepted:
        node.get_logger().error('Goal rejected')
        sys.exit(1)
    done = send.result().get_result_async()
    rclpy.spin_until_future_complete(node, done)
    result = done.result().result
    ok = result.error_code.val == MoveItErrorCodes.SUCCESS
    if ok:
        final = result.planned_trajectory.joint_trajectory.points[-1].positions
        node.get_logger().info('%s. Final joints (deg): %s' % (
            'Planned' if args.plan_only else 'Done',
            ', '.join(f'{n}={v * 57.29578:.2f}' for n, v in zip(JOINTS, final))))
    else:
        node.get_logger().error(
            f'MoveIt failed (error code {result.error_code.val}). Usually the target is out of reach, '
            'or --down asks for an orientation this 5-axis arm cannot reach there.')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
