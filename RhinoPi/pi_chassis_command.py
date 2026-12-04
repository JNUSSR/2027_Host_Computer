#!/usr/bin/env python3
"""Send a short, low-speed test command to the STM32 USB CDC port."""

import argparse
import os
import select
import struct
import termios
import time

RATE_HZ = 50
MAX_DURATION = 2.0


class UsbCdcPort:
    def __init__(self, path, baud):
        self.path = path
        self.baud = baud
        self.fd = None

    def __enter__(self):
        self.fd = os.open(self.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        settings = termios.tcgetattr(self.fd)
        settings[0] = 0
        settings[1] = 0
        settings[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
        settings[3] = 0
        settings[4] = getattr(termios, f"B{self.baud}")
        settings[5] = getattr(termios, f"B{self.baud}")
        settings[6][termios.VMIN] = 0
        settings[6][termios.VTIME] = 0
        termios.tcsetattr(self.fd, termios.TCSANOW, settings)
        termios.tcflush(self.fd, termios.TCIOFLUSH)
        return self

    def __exit__(self, exc_type, exc_value, traceback):
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def write(self, data):
        remaining = memoryview(data)
        deadline = time.monotonic() + 0.2
        while remaining:
            timeout = deadline - time.monotonic()
            if timeout <= 0:
                raise TimeoutError("USB CDC write timed out")
            _, writable, _ = select.select([], [self.fd], [], timeout)
            if not writable:
                raise TimeoutError("USB CDC write timed out")
            try:
                written = os.write(self.fd, remaining)
            except BlockingIOError:
                continue
            remaining = remaining[written:]


def crc16_ccitt(data):
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def make_frame(sequence, armed, vx, vy, wz):
    payload = struct.pack("<2sBBBhhh", b"\xA5\x5A", 1, int(armed), sequence & 0xFF,
                          vx, vy, wz)
    return payload + struct.pack("<H", crc16_ccitt(payload))


def send_for(port, command, duration, armed):
    vx, vy, wz = command
    deadline = time.monotonic() + duration
    sequence = 0
    interval = 1.0 / RATE_HZ
    while time.monotonic() < deadline:
        started = time.monotonic()
        port.write(make_frame(sequence, armed, vx, vy, wz))
        sequence += 1
        time.sleep(max(0.0, interval - (time.monotonic() - started)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", default="/dev/ttyACM0", help="STM32 USB CDC device")
    parser.add_argument("--baud", type=int, default=115200, help="CDC line rate, ignored by USB CDC")
    parser.add_argument("--direction", choices=("forward", "backward", "left", "right",
                                                "rotate-left", "rotate-right", "stop"),
                        default="forward")
    parser.add_argument("--duration", type=float, default=0.5,
                        help="motion duration in seconds, maximum 2.0")
    args = parser.parse_args()
    if not 0.0 < args.duration <= MAX_DURATION:
        parser.error("--duration must be greater than 0 and at most 2 seconds")

    commands = {
        "forward": (200, 0, 0),
        "backward": (-200, 0, 0),
        "left": (0, 200, 0),
        "right": (0, -200, 0),
        "rotate-left": (0, 0, 200),
        "rotate-right": (0, 0, -200),
        "stop": (0, 0, 0),
    }
    with UsbCdcPort(args.port, args.baud) as port:
        # Prove OFF, then hold an armed neutral command through the firmware's
        # 200 ms neutral gate and steering motor acquisition.
        send_for(port, (0, 0, 0), 0.1, False)
        send_for(port, (0, 0, 0), 0.5, True)
        if args.direction != "stop":
            send_for(port, commands[args.direction], args.duration, True)
        send_for(port, (0, 0, 0), 0.1, False)


if __name__ == "__main__":
    main()
