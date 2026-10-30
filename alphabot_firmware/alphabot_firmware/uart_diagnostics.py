#!/usr/bin/env python3
"""Read Pico UART data directly from a serial device."""

import argparse
import sys
import time

import serial
from serial import SerialException


def parse_arguments():
    parser = argparse.ArgumentParser(
        description="Test the Raspberry Pi UART connection to the Pico."
    )
    parser.add_argument(
        "--port", default="/dev/serial0", help="UART device path (default: /dev/serial0)"
    )
    parser.add_argument(
        "--baudrate", type=int, default=115200, help="UART baud rate (default: 115200)"
    )
    parser.add_argument(
        "--duration", type=float, default=10.0, help="Seconds to listen; 0 listens until Ctrl-C"
    )
    parser.add_argument(
        "--send-reset", action="store_true", help="Send RESET_STATE after opening the port"
    )
    return parser.parse_args()


def main():
    args = parse_arguments()
    if args.duration < 0:
        print("--duration must be zero or positive.", file=sys.stderr)
        return 2

    try:
        connection = serial.Serial(
            port=args.port,
            baudrate=args.baudrate,
            timeout=0.25,
        )
    except SerialException as error:
        print(f"Could not open {args.port}: {error}", file=sys.stderr)
        print(
            "Check that UART is enabled, the serial login console is disabled, "
            "and your user can access the device.",
            file=sys.stderr,
        )
        return 1

    print(f"Opened {args.port} at {args.baudrate} baud.")
    print("Listening for Pico messages. Press Ctrl-C to stop.")

    try:
        if args.send_reset:
            connection.write(b"RESET_STATE\n")
            connection.flush()
            print("TX: RESET_STATE")

        deadline = None if args.duration == 0 else time.monotonic() + args.duration
        received_message = False
        while deadline is None or time.monotonic() < deadline:
            raw_line = connection.readline()
            if not raw_line:
                continue
            received_message = True
            print(f"RX: {raw_line.decode('utf-8', errors='replace').rstrip()}")
    except KeyboardInterrupt:
        pass
    finally:
        connection.close()

    if not received_message:
        print("No data received. Check Pico TX -> Pi RX wiring and Pico firmware output.")
    return 0


if __name__ == "__main__":
    sys.exit(main())