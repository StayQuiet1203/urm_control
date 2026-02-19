#!/usr/bin/env python3
"""
Feetech Servo Reader - ROS2 Humble version
Config 3: 8 servos (IDs 1-8), 7 joints + 1 gripper

Publishes joint angles to /servo_angles (Float64MultiArray)
"""
import sys
import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "scservo_sdk"))
sys.path.insert(0, os.path.dirname(__file__))
from scservo_sdk import *

SERIAL_PORT = '/dev/ttyACM0'
BAUDRATE = 1000000
NUM_SERVOS = 8


class ServoReaderNode(Node):
    def __init__(self):
        super().__init__('servo_reader_node')

        self.declare_parameter('port', SERIAL_PORT)
        self.declare_parameter('num_servos', NUM_SERVOS)

        port = self.get_parameter('port').value
        self.num_servos = self.get_parameter('num_servos').value

        self.pub = self.create_publisher(Float64MultiArray, '/servo_angles', 10)
        self.timer = self.create_timer(1.0 / 50.0, self.timer_callback)

        self.portHandler = PortHandler(port)
        self.packetHandler = sms_sts(self.portHandler)

        if not self.portHandler.openPort():
            self.get_logger().error(f'Failed to open port {port}')
            raise RuntimeError(f'Failed to open port {port}')

        if not self.portHandler.setBaudRate(BAUDRATE):
            self.get_logger().error('Failed to set baudrate')
            raise RuntimeError('Failed to set baudrate')

        self.get_logger().info(f'Serial port {port} opened at {BAUDRATE} baud')

        self.groupSyncRead = GroupSyncRead(self.packetHandler, SMS_STS_PRESENT_POSITION_L, 4)
        self.zero_angles = [0.0] * self.num_servos
        self.angle_offset = [0.0] * self.num_servos
        self.target_angle_offset = [0.0] * self.num_servos

        self._init_servos()

    def _init_servos(self):
        self.get_logger().info("Calibrating servo positions... DON'T MOVE!")

        for i in range(self.num_servos):
            scs_id = i + 1
            self.packetHandler.unLockEprom(scs_id)
            time.sleep(0.1)

            self.packetHandler.write2ByteTxRx(scs_id, SMS_STS_OFS_L, 0)
            time.sleep(0.1)

            raw_pos, result, error = self.packetHandler.read2ByteTxRx(scs_id, SMS_STS_PRESENT_POSITION_L)

            homing_offset = raw_pos - 2047
            if homing_offset < 0:
                encoded_offset = (1 << 11) | abs(homing_offset)
            else:
                encoded_offset = homing_offset

            comm, error = self.packetHandler.write2ByteTxRx(scs_id, SMS_STS_OFS_L, encoded_offset)
            if error == 0:
                self.get_logger().info(f'Servo ID:{scs_id} calibrated OK')
            time.sleep(0.1)

            self.packetHandler.LockEprom(scs_id)
            time.sleep(0.1)

        for i in range(self.num_servos):
            scs_id = i + 1
            self.groupSyncRead.addParam(scs_id)

        self.groupSyncRead.txRxPacket()

        for i in range(self.num_servos):
            scs_id = i + 1
            scs_data_result, scs_error = self.groupSyncRead.isAvailable(scs_id, SMS_STS_PRESENT_POSITION_L, 4)
            if scs_data_result:
                self.zero_angles[i] = self.groupSyncRead.getData(scs_id, SMS_STS_PRESENT_POSITION_L, 2)
            else:
                self.zero_angles[i] = 2047
                self.get_logger().warn(f'ID:{scs_id} read failed, using default 2047')

        self.groupSyncRead.clearParam()
        self.get_logger().info(f'Zero positions: {[int(z) for z in self.zero_angles]}')

    def timer_callback(self):
        step_size = 1.0

        for i in range(self.num_servos):
            self.groupSyncRead.addParam(i + 1)

        scs_comm_result = self.groupSyncRead.txRxPacket()
        if scs_comm_result != COMM_SUCCESS:
            self.get_logger().warn('GroupSyncRead failed')
            self.groupSyncRead.clearParam()
            return

        for i in range(self.num_servos):
            scs_id = i + 1
            scs_data_result, scs_error = self.groupSyncRead.isAvailable(scs_id, SMS_STS_PRESENT_POSITION_L, 4)
            if scs_data_result:
                current_pos = self.groupSyncRead.getData(scs_id, SMS_STS_PRESENT_POSITION_L, 2)
                if current_pos is not None:
                    new_angle = (current_pos - self.zero_angles[i]) / 4096.0 * 360.0
                    if abs(new_angle - self.target_angle_offset[i]) > step_size:
                        self.target_angle_offset[i] = new_angle

        self.groupSyncRead.clearParam()

        for i in range(self.num_servos):
            delta = self.target_angle_offset[i] - self.angle_offset[i]
            self.angle_offset[i] += delta * 0.2

        msg = Float64MultiArray()
        msg.data = self.angle_offset
        self.pub.publish(msg)

    def destroy_node(self):
        self.portHandler.closePort()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = ServoReaderNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
