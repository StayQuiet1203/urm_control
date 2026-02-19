"""
Feetech Servo Zero Calibration & Live Position Test - Windows Compatible
Config 3: 8 servos (IDs 1-8)

Calibrates all servos to their mid-position (2047) and then
continuously prints raw positions so you can verify each servo responds.

Usage:
    python servo_zero_test.py           (auto-detect port)
    python servo_zero_test.py COM3      (specify port)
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


def calibrate_servos(packetHandler):
    """Set homing offset so that current position reads as 2047 (center)."""
    print("\n=== Calibrating servo mid-positions... DON'T MOVE THE ARM! ===\n")

    for scs_id in range(1, NUM_SERVOS + 1):
        packetHandler.unLockEprom(scs_id)
        time.sleep(0.1)

        packetHandler.write2ByteTxRx(scs_id, SMS_STS_OFS_L, 0)
        time.sleep(0.1)

        raw_pos, result, error = packetHandler.read2ByteTxRx(scs_id, SMS_STS_PRESENT_POSITION_L)
        if result != COMM_SUCCESS:
            print(f"  [ID:{scs_id}] FAILED to read position: {packetHandler.getTxRxResult(result)}")
            packetHandler.LockEprom(scs_id)
            continue

        homing_offset = raw_pos - 2047
        if homing_offset < 0:
            encoded_offset = (1 << 11) | abs(homing_offset)
        else:
            encoded_offset = homing_offset

        comm, error = packetHandler.write2ByteTxRx(scs_id, SMS_STS_OFS_L, encoded_offset)
        if error == 0:
            print(f"  [ID:{scs_id}] OK  (raw: {raw_pos}, offset: {homing_offset})")
        else:
            print(f"  [ID:{scs_id}] Write error: {error}")
        time.sleep(0.1)

        packetHandler.LockEprom(scs_id)
        time.sleep(0.1)

    print("\nCalibration complete!\n")


def live_read(packetHandler):
    """Continuously read and display all servo positions."""
    groupSyncRead = GroupSyncRead(packetHandler, SMS_STS_PRESENT_POSITION_L, 4)
    angle_pos = np.zeros(NUM_SERVOS)

    print("=== Live Servo Positions (press Ctrl+C to stop) ===\n")
    print("  " + "  ".join([f"ID{i+1:>2}" for i in range(NUM_SERVOS)]))
    print("  " + "-" * (NUM_SERVOS * 6))

    try:
        while True:
            for scs_id in range(1, NUM_SERVOS + 1):
                groupSyncRead.addParam(scs_id)

            scs_comm_result = groupSyncRead.txRxPacket()
            if scs_comm_result != COMM_SUCCESS:
                print(f"Comm error: {packetHandler.getTxRxResult(scs_comm_result)}")
                groupSyncRead.clearParam()
                time.sleep(0.1)
                continue

            for scs_id in range(1, NUM_SERVOS + 1):
                scs_data_result, scs_error = groupSyncRead.isAvailable(
                    scs_id, SMS_STS_PRESENT_POSITION_L, 4
                )
                if scs_data_result:
                    pos = groupSyncRead.getData(scs_id, SMS_STS_PRESENT_POSITION_L, 2)
                    angle_pos[scs_id - 1] = pos
                else:
                    angle_pos[scs_id - 1] = -1

            positions_str = "  ".join([f"{int(p):>5}" for p in angle_pos])
            print(f"\r  {positions_str}", end="", flush=True)
            groupSyncRead.clearParam()
            time.sleep(0.05)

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

    calibrate_servos(packetHandler)
    live_read(packetHandler)

    portHandler.closePort()


if __name__ == "__main__":
    main()
