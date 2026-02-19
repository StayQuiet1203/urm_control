"""
Set Feetech Servo ID - Windows Compatible
Config 3 uses servos #1 through #8.

IMPORTANT: Connect ONLY ONE servo at a time when changing IDs!

Usage:
    python set_servo_id.py              (auto-detect port, interactive)
    python set_servo_id.py COM3         (specify port)
    python set_servo_id.py COM3 5       (specify port and target ID)
"""
import sys
import os
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from scservo_sdk import *
from detect_port import get_port

BAUDRATE = 1000000


def set_servo_id(port_name, new_id):
    portHandler = PortHandler(port_name)
    packetHandler = sms_sts(portHandler)

    if not portHandler.openPort():
        print(f"ERROR: Failed to open {port_name}")
        return False

    if not portHandler.setBaudRate(BAUDRATE):
        print("ERROR: Failed to set baudrate")
        portHandler.closePort()
        return False

    print(f"Port {port_name} opened at {BAUDRATE} baud")
    print(f"Setting servo ID to: {new_id}")
    print("Make sure ONLY ONE servo is connected!\n")

    packetHandler.unLockEprom(BROADCAST_ID)
    time.sleep(0.1)

    result, error = packetHandler.write1ByteTxRx(BROADCAST_ID, SMS_STS_ID, new_id)
    if result != COMM_SUCCESS:
        print(f"FAILED: {packetHandler.getTxRxResult(result)}")
        packetHandler.LockEprom(BROADCAST_ID)
        portHandler.closePort()
        return False

    print(f"SUCCESS: Servo ID set to {new_id}")
    time.sleep(0.1)

    packetHandler.LockEprom(new_id)
    time.sleep(0.1)
    portHandler.closePort()
    return True


if __name__ == "__main__":
    port = get_port()

    if len(sys.argv) > 2:
        target_id = int(sys.argv[2])
    else:
        print("\n=== Feetech Servo ID Assignment (Config 3: IDs 1-8) ===")
        print("Connect ONE servo at a time, then assign its ID.\n")
        target_id = int(input("Enter new servo ID (1-8): ").strip())

    if not 1 <= target_id <= 8:
        print("ERROR: ID must be between 1 and 8 for Config 3")
        sys.exit(1)

    set_servo_id(port, target_id)
