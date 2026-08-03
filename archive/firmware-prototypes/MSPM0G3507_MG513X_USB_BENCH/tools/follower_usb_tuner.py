#!/usr/bin/env python3
"""Use a wireless USB UART as a safe MSPM0 follower test transmitter."""

import argparse
import struct
import time

import serial


SOF0 = 0xA5
SOF1 = 0x5A
VERSION = 0x01
FLAG_RUN = 0x01
FLAG_ESTOP = 0x02


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def make_frame(sequence: int, linear: int, angular: int, tick: int, flags: int) -> bytes:
    payload = struct.pack(
        "<BBBBHhhH",
        SOF0,
        SOF1,
        VERSION,
        flags,
        sequence & 0xFFFF,
        linear,
        angular,
        tick & 0xFFFF,
    )
    return payload + struct.pack("<H", crc16_ccitt(payload))


def send_stop(port: serial.Serial, sequence: int, tick: int) -> None:
    for offset in range(12):
        port.write(make_frame(sequence + offset, 0, 0, tick + offset, FLAG_ESTOP))
        time.sleep(0.01)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Send safe leader frames and print follower telemetry."
    )
    parser.add_argument("--port", required=True, help="Wireless USB COM port, for example COM8")
    parser.add_argument("--run", action="store_true", help="Enable motion; omitted means monitor/STOP only")
    parser.add_argument("--linear", type=int, default=0, help="Test speed in mm/s; start with 80")
    parser.add_argument("--angular", type=int, default=0, help="Yaw rate in mrad/s; start with 0")
    parser.add_argument("--duration", type=float, default=10.0, help="Test duration in seconds")
    args = parser.parse_args()

    if not -150 <= args.linear <= 150:
        parser.error("--linear must stay between -150 and 150 mm/s for bench testing")
    if not -800 <= args.angular <= 800:
        parser.error("--angular must stay between -800 and 800 mrad/s for bench testing")
    if args.duration <= 0 or args.duration > 60:
        parser.error("--duration must be greater than 0 and no more than 60 seconds")
    if args.run and args.linear == 0 and args.angular == 0:
        parser.error("--run requires a non-zero --linear or --angular command")

    sequence = 0
    tick = 0
    receive_buffer = bytearray()
    flags = FLAG_RUN if args.run else 0
    started = time.monotonic()
    next_send = started

    print("Opened", args.port, "at 115200 8N1")
    print("RUN" if args.run else "MONITOR/STOP", "linear=", args.linear, "angular=", args.angular)
    print("The follower intentionally buffers about 1.5 s before RUN motion.")

    with serial.Serial(args.port, 115200, timeout=0, write_timeout=0.2) as port:
        try:
            while time.monotonic() - started < args.duration:
                now = time.monotonic()
                if now >= next_send:
                    port.write(make_frame(sequence, args.linear, args.angular, tick, flags))
                    sequence = (sequence + 1) & 0xFFFF
                    tick = (tick + 1) & 0xFFFF
                    next_send += 0.01
                    if next_send < now - 0.05:
                        next_send = now + 0.01

                waiting = port.in_waiting
                if waiting:
                    receive_buffer.extend(port.read(waiting))
                    while b"\n" in receive_buffer:
                        raw_line, _, remainder = receive_buffer.partition(b"\n")
                        receive_buffer = bytearray(remainder)
                        text = raw_line.decode("ascii", errors="ignore").strip()
                        if text.startswith("FOL,"):
                            print(text)
                time.sleep(0.001)
        except KeyboardInterrupt:
            print("Interrupted; sending emergency stop...")
        finally:
            send_stop(port, sequence, tick)
            print("Emergency-stop frames sent.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
