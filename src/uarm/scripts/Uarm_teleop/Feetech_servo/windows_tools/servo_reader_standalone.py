"""
Standalone Feetech Servo Reader - Windows Compatible (No ROS required)
Config 3: 8 servos (IDs 1-8), 7 joint angles + 1 gripper

Reads servo positions, computes angle offsets from the calibrated zero,
and prints them in real-time. This is the Windows equivalent of
feetech_servo_reader.py (which requires ROS).

Usage:
    python servo_reader_standalone.py           (auto-detect port)
    python servo_reader_standalone.py COM3      (specify port)
"""
import sys
import os
import time
import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from scservo_sdk import *
from detect_port import get_port

BAUDRATE = 1000000
NUM_SERVOS = 8
READ_RATE_HZ = 50


def calibrate_and_get_zeros(packetHandler):
    """Calibrate servos and return their zero positions."""
    print("\nCalibrating... DON'T MOVE THE ARM!")
    zero_angles = [2047.0] * NUM_SERVOS

    for scs_id in range(1, NUM_SERVOS + 1):
        packetHandler.unLockEprom(scs_id)
        time.sleep(0.1)
        packetHandler.write2ByteTxRx(scs_id, SMS_STS_OFS_L, 0)
        time.sleep(0.1)

        raw_pos, result, error = packetHandler.read2ByteTxRx(scs_id, SMS_STS_PRESENT_POSITION_L)
        if result != COMM_SUCCESS:
            print(f"  [ID:{scs_id}] read failed, using default 2047")
            packetHandler.LockEprom(scs_id)
            continue

        homing_offset = raw_pos - 2047
        encoded_offset = ((1 << 11) | abs(homing_offset)) if homing_offset < 0 else homing_offset
        packetHandler.write2ByteTxRx(scs_id, SMS_STS_OFS_L, encoded_offset)
        time.sleep(0.1)
        packetHandler.LockEprom(scs_id)
        time.sleep(0.1)

    groupSyncRead = GroupSyncRead(packetHandler, SMS_STS_PRESENT_POSITION_L, 4)
    for scs_id in range(1, NUM_SERVOS + 1):
        groupSyncRead.addParam(scs_id)

    groupSyncRead.txRxPacket()
    for scs_id in range(1, NUM_SERVOS + 1):
        scs_data_result, _ = groupSyncRead.isAvailable(scs_id, SMS_STS_PRESENT_POSITION_L, 4)
        if scs_data_result:
            zero_angles[scs_id - 1] = groupSyncRead.getData(scs_id, SMS_STS_PRESENT_POSITION_L, 2)
    groupSyncRead.clearParam()

    print(f"Zero positions: {[int(z) for z in zero_angles]}\n")
    return zero_angles


def run_reader(packetHandler, zero_angles):
    """Read servo positions and display angle offsets (degrees)."""
    groupSyncRead = GroupSyncRead(packetHandler, SMS_STS_PRESENT_POSITION_L, 4)
    angle_offset = np.zeros(NUM_SERVOS)
    target_angle = np.zeros(NUM_SERVOS)
    step_size = 1.0
    dt = 1.0 / READ_RATE_HZ

    print("=== Servo Angle Offsets in Degrees (Ctrl+C to stop) ===")
    labels = [f"J{i+1}" for i in range(NUM_SERVOS - 1)] + ["Grip"]
    print("  " + "  ".join([f"{l:>7}" for l in labels]))

    try:
        while True:
            for scs_id in range(1, NUM_SERVOS + 1):
                groupSyncRead.addParam(scs_id)

            scs_comm_result = groupSyncRead.txRxPacket()
            if scs_comm_result != COMM_SUCCESS:
                groupSyncRead.clearParam()
                time.sleep(dt)
                continue

            for i in range(NUM_SERVOS):
                scs_id = i + 1
                scs_data_result, _ = groupSyncRead.isAvailable(scs_id, SMS_STS_PRESENT_POSITION_L, 4)
                if scs_data_result:
                    current_pos = groupSyncRead.getData(scs_id, SMS_STS_PRESENT_POSITION_L, 2)
                    if current_pos is not None:
                        new_angle = (current_pos - zero_angles[i]) / 4096.0 * 360.0
                        if abs(new_angle - target_angle[i]) > step_size:
                            target_angle[i] = new_angle

            groupSyncRead.clearParam()

            for _ in range(5):
                for i in range(NUM_SERVOS):
                    delta = target_angle[i] - angle_offset[i]
                    angle_offset[i] += delta * 0.2
                vals = "  ".join([f"{a:>7.1f}" for a in angle_offset])
                print(f"\r  {vals}", end="", flush=True)
                time.sleep(dt)

    except KeyboardInterrupt:
        print("\n\nStopped.")


def main():
    port_name = get_port()
    portHandler = PortHandler(port_name)
    packetHandler = sms_sts(portHandler)

    if not portHandler.openPort():
        print(f"ERROR: Failed to open {port_name}")
        sys.exit(1)

    if not portHandler.setBaudRate(BAUDRATE):
        print("ERROR: Failed to set baudrate")
        portHandler.closePort()
        sys.exit(1)

    print(f"Port {port_name} opened at {BAUDRATE} baud")

    zero_angles = calibrate_and_get_zeros(packetHandler)
    run_reader(packetHandler, zero_angles)

    portHandler.closePort()


if __name__ == "__main__":
    main()
