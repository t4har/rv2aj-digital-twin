#!/usr/bin/env python3
"""Move the RV-2AJ through a few poses with the arm_controller (sim or, later, the real robot).

    ros2 run rv2aj_bringup demo_trajectory.py
"""
import math
import sys

import rclpy
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

JOINTS = ['j1', 'j2', 'j3', 'j5', 'j6']
# (seconds from start, MELFA joint angles in degrees: J1 J2 J3 J5 J6)
WAYPOINTS = [
    (4.0, [0.0, 21.19, 72.78, 86.03, 0.0]),     # real robot sample: tool at X250 Y0 Z450, pointing down
    (8.0, [45.0, 21.19, 72.78, 86.03, 90.0]),
    (12.0, [-45.0, 30.0, 60.0, 60.0, -90.0]),
    (16.0, [0.0, 0.0, 0.0, 0.0, 0.0]),          # straight up
]


def main():
    rclpy.init()
    node = Node('rv2aj_demo_trajectory')
    client = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    if not client.wait_for_server(timeout_sec=15.0):
        node.get_logger().error('arm_controller is not running. Start sim.launch.py first.')
        sys.exit(1)

    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = JOINTS
    for t, degrees in WAYPOINTS:
        point = JointTrajectoryPoint()
        point.positions = [math.radians(d) for d in degrees]
        point.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
        goal.trajectory.points.append(point)

    node.get_logger().info(f'Sending {len(WAYPOINTS)} waypoints...')
    send = client.send_goal_async(goal)
    rclpy.spin_until_future_complete(node, send)
    handle = send.result()
    if not handle.accepted:
        node.get_logger().error('Trajectory rejected')
        sys.exit(1)
    result = handle.get_result_async()
    rclpy.spin_until_future_complete(node, result)
    code = result.result().result.error_code
    node.get_logger().info('Done' if code == 0 else f'Controller reported error code {code}')
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if code == 0 else 1)


if __name__ == '__main__':
    main()
