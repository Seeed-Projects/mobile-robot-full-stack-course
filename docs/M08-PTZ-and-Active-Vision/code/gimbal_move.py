#!/usr/bin/env python3
"""Send absolute pan and tilt target angles to a WHEELTEC C06 controller."""
import argparse
import os
import termios
import time


def main():
    parser = argparse.ArgumentParser(description="Move C06 gimbal to two absolute angles.")
    parser.add_argument("pan", type=int, help="physical horizontal target (9-171)")
    parser.add_argument("tilt", type=int, help="physical vertical target (9-171)")
    parser.add_argument("--port", default="/dev/ttyACM0", help="serial device")
    args = parser.parse_args()
    if not 9 <= args.pan <= 171 or not 9 <= args.tilt <= 171:
        parser.error("pan and tilt must be 9-171; respect your mechanical limits")
    # This installation has the servo channels swapped: C06 field 1 is tilt.
    frame = bytes([0xff, 0xfe, args.tilt, args.pan, 0, 0, 0, 0, 0, args.pan ^ args.tilt])
    fd = os.open(args.port, os.O_RDWR | os.O_NOCTTY)
    try:
        config = termios.tcgetattr(fd)
        config[0] = config[1] = config[3] = 0
        config[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        config[4] = config[5] = termios.B115200
        config[6][termios.VMIN] = 0
        config[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, config)
        # Repetition follows the vendor example's 20 Hz rate.
        for _ in range(40):
            os.write(fd, frame)
            time.sleep(0.05)
        termios.tcdrain(fd)
    finally:
        os.close(fd)
    print(f"Sent targets: pan={args.pan}°, tilt={args.tilt}°; frame={frame.hex(' ')}")
    print("Targets sent; physical position cannot be verified without position feedback.")


if __name__ == "__main__":
    main()
