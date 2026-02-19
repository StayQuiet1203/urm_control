#!/usr/bin/env python3
"""
Franka FR3 Follower Arm Controller - ROS2 Humble

Subscribes to /servo_angles from the U-Arm servo reader,
maps the joint angles, and sends them to the Franka FR3
via the /franka/joint_position_command topic.

Config 3 U-Arm has 8 servos: 7 joints + 1 gripper
Franka FR3 has 7 joints + 1 gripper

Usage:
    ros2 run uarm_ros2 franka_follower
    OR
    python3 ros2_franka_follower.py
"""
import numpy as np
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray


class FrankaFollowerNode(Node):
    def __init__(self):
        super().__init__('franka_follower_node')

        self.declare_parameter('joint_scale', [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
        self.declare_parameter('joint_offset', [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0])
        self.declare_parameter('joint_direction', [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
        self.declare_parameter('gripper_scale', 1.0)

        self.joint_scale = np.array(self.get_parameter('joint_scale').value)
        self.joint_offset = np.array(self.get_parameter('joint_offset').value)
        self.joint_direction = np.array(self.get_parameter('joint_direction').value)
        self.gripper_scale = self.get_parameter('gripper_scale').value

        # Franka FR3 joint limits (radians)
        self.joint_limits_lower = np.array([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973])
        self.joint_limits_upper = np.array([2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973])

        self.sub = self.create_subscription(
            Float64MultiArray,
            '/servo_angles',
            self.servo_callback,
            10
        )

        self.joint_pub = self.create_publisher(
            Float64MultiArray,
            '/franka/joint_position_command',
            10
        )

        self.gripper_pub = self.create_publisher(
            Float64MultiArray,
            '/franka/gripper_command',
            10
        )

        self.get_logger().info('Franka FR3 follower node started')
        self.get_logger().info('Subscribing to /servo_angles')
        self.get_logger().info('Publishing to /franka/joint_position_command and /franka/gripper_command')
        self.get_logger().info('')
        self.get_logger().info('NOTE: You need to connect this to your Franka FR3 controller.')
        self.get_logger().info('Remap /franka/joint_position_command to your Franka joint controller topic.')

    def servo_callback(self, msg):
        if len(msg.data) < 8:
            self.get_logger().warn(f'Expected 8 values, got {len(msg.data)}')
            return

        servo_angles_deg = np.array(msg.data[:7])
        gripper_value = msg.data[7]

        # Convert degrees to radians
        servo_angles_rad = np.deg2rad(servo_angles_deg)

        # Apply direction, scale, and offset mapping
        # Adjust joint_direction, joint_scale, joint_offset parameters
        # to match your specific U-Arm to Franka mapping
        franka_joints = self.joint_direction * self.joint_scale * servo_angles_rad + self.joint_offset

        # Clamp to Franka joint limits
        franka_joints = np.clip(franka_joints, self.joint_limits_lower, self.joint_limits_upper)

        joint_msg = Float64MultiArray()
        joint_msg.data = franka_joints.tolist()
        self.joint_pub.publish(joint_msg)

        gripper_msg = Float64MultiArray()
        gripper_width = np.clip(gripper_value * self.gripper_scale, 0.0, 0.08)
        gripper_msg.data = [gripper_width]
        self.gripper_pub.publish(gripper_msg)


def main(args=None):
    rclpy.init(args=args)
    node = FrankaFollowerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
