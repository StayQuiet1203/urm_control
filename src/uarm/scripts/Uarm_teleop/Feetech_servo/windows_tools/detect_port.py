"""Auto-detect the Feetech servo USB-to-serial adapter COM port on Windows."""
import sys
import serial.tools.list_ports


def find_servo_port():
    """Return the COM port name for the Feetech servo adapter, or None."""
    ports = serial.tools.list_ports.comports()
    if not ports:
        return None

    print("Available COM ports:")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device}  -  {p.description}  (hwid: {p.hwid})")

    if len(ports) == 1:
        print(f"\nAuto-selected: {ports[0].device}")
        return ports[0].device

    while True:
        choice = input(f"\nSelect port number [0-{len(ports)-1}]: ").strip()
        if choice.isdigit() and 0 <= int(choice) < len(ports):
            return ports[int(choice)].device
        print("Invalid choice, try again.")


def get_port(default=None):
    """Get port from command-line arg, environment, or interactive selection."""
    if len(sys.argv) > 1:
        return sys.argv[1]
    if default:
        return default
    port = find_servo_port()
    if port is None:
        print("ERROR: No COM ports found. Is the USB adapter plugged in?")
        sys.exit(1)
    return port


if __name__ == "__main__":
    port = find_servo_port()
    if port:
        print(f"\nDetected port: {port}")
    else:
        print("No COM ports found.")
