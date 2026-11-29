#!/usr/bin/env python3
"""Gazebo only: make the gripper's second finger follow the first.

Gazebo's default physics engine (DART) can't simulate URDF mimic joints, so in Gazebo the
second finger is a separate joint with its own gripper controller. This node watches the
first finger and sends the mirrored position to that controller.
(A ForwardCommandController on that joint did not move it in gz_ros2_control; a
GripperActionController does, so that is what is used.)
"""
import time

import rclpy
from control_msgs.action import GripperCommand
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import JointState


class MimicRelay(Node):
    def __init__(self):
        super().__init__('gripper_mimic_relay')
        self.source = self.declare_parameter('source_joint', 'gripper_finger_joint').value
        self.multiplier = self.declare_parameter('multiplier', -1.0).value  # as in the URDF mimic
        self.target = None
        self.sent = None
        self.sent_at = 0.0
        self.client = ActionClient(self, GripperCommand, '/gripper_mimic_controller/gripper_cmd')
        self.create_subscription(JointState, '/joint_states', self.on_state, 10)
        self.create_timer(0.1, self.flush)

    def on_state(self, msg):
        if self.source in msg.name:
            self.target = self.multiplier * msg.position[msg.name.index(self.source)]
            if self.sent is None or abs(self.target - self.sent) > 5e-4:
                self.flush()

    def flush(self):
        if self.target is None or not self.client.server_is_ready():
            return
        if self.sent is not None and abs(self.target - self.sent) < 1e-5:
            return
        if time.monotonic() - self.sent_at < 0.05:
            return
        goal = GripperCommand.Goal()
        goal.command.position = self.target
        goal.command.max_effort = 50.0
        self.client.send_goal_async(goal)
        self.sent, self.sent_at = self.target, time.monotonic()


def main():
    rclpy.init()
    try:
        rclpy.spin(MimicRelay())
    except (KeyboardInterrupt, Exception):  # Ctrl+C / shutdown
        pass


if __name__ == '__main__':
    main()
