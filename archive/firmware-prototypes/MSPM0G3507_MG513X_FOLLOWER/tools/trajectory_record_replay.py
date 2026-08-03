#!/usr/bin/env python3
"""Record leader radio frames and safely replay them to the MG513X follower."""

from __future__ import annotations

import argparse
import csv
import json
import math
import struct
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path

import serial
from serial.tools import list_ports


BAUD = 115200
FRAME_SIZE = 14
SOF = b"\xA5\x5A"
VERSION = 1
FLAG_RUN = 0x01
FLAG_ESTOP = 0x02


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


@dataclass
class MotionFrame:
    host_ms: float
    flags: int
    sequence: int
    linear_mm_s: int
    angular_mrad_s: int
    leader_tick_10ms: int

    @property
    def running(self) -> bool:
        return bool(self.flags & FLAG_RUN)

    @property
    def emergency_stop(self) -> bool:
        return bool(self.flags & FLAG_ESTOP)


class FrameParser:
    def __init__(self) -> None:
        self.buffer = bytearray()
        self.crc_errors = 0
        self.discarded_bytes = 0

    def feed(self, data: bytes, host_ms: float) -> list[MotionFrame]:
        self.buffer.extend(data)
        frames: list[MotionFrame] = []
        while True:
            start = self.buffer.find(SOF)
            if start < 0:
                if self.buffer[-1:] == SOF[:1]:
                    self.discarded_bytes += max(0, len(self.buffer) - 1)
                    del self.buffer[:-1]
                else:
                    self.discarded_bytes += len(self.buffer)
                    self.buffer.clear()
                break
            if start:
                self.discarded_bytes += start
                del self.buffer[:start]
            if len(self.buffer) < FRAME_SIZE:
                break
            raw = bytes(self.buffer[:FRAME_SIZE])
            received_crc = struct.unpack_from("<H", raw, 12)[0]
            if raw[2] != VERSION or crc16_ccitt(raw[:12]) != received_crc:
                self.crc_errors += 1
                del self.buffer[0]
                continue
            _, _, _, flags, sequence, linear, angular, tick, _ = struct.unpack(
                "<BBBBHhhHH", raw
            )
            frames.append(
                MotionFrame(host_ms, flags, sequence, linear, angular, tick)
            )
            del self.buffer[:FRAME_SIZE]
        return frames


def encode_frame(sequence: int, tick: int, flags: int,
                 linear_mm_s: int, angular_mrad_s: int) -> bytes:
    payload = struct.pack(
        "<BBBBHhhH",
        0xA5,
        0x5A,
        VERSION,
        flags & 0xFF,
        sequence & 0xFFFF,
        linear_mm_s,
        angular_mrad_s,
        tick & 0xFFFF,
    )
    return payload + struct.pack("<H", crc16_ccitt(payload))


def send_estop(port: serial.Serial, sequence: int, tick: int) -> None:
    for offset in range(20):
        port.write(encode_frame(sequence + offset, tick + offset,
                                FLAG_ESTOP, 0, 0))
        time.sleep(0.01)
    port.flush()


def save_recording(path: Path, frames: list[MotionFrame], port_name: str,
                   crc_errors: int, discarded_bytes: int) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    document = {
        "format": "dualcar-trajectory-v1",
        "created_local": time.strftime("%Y-%m-%d %H:%M:%S"),
        "source_port": port_name,
        "baud": BAUD,
        "frame_period_ms": 10,
        "crc_errors": crc_errors,
        "discarded_bytes": discarded_bytes,
        "frames": [asdict(frame) for frame in frames],
    }
    path.write_text(json.dumps(document, ensure_ascii=False, indent=2),
                    encoding="utf-8")
    csv_path = path.with_suffix(".csv")
    with csv_path.open("w", newline="", encoding="utf-8-sig") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(asdict(frames[0]).keys()))
        writer.writeheader()
        writer.writerows(asdict(frame) for frame in frames)
    print(f"Saved JSON: {path.resolve()}")
    print(f"Saved CSV : {csv_path.resolve()}")


def load_recording(path: Path) -> list[MotionFrame]:
    document = json.loads(path.read_text(encoding="utf-8"))
    if document.get("format") != "dualcar-trajectory-v1":
        raise ValueError("not a dualcar-trajectory-v1 file")
    frames = [MotionFrame(**item) for item in document.get("frames", [])]
    if not frames:
        raise ValueError("trajectory contains no frames")
    return frames


def tick_gap(previous: MotionFrame, current: MotionFrame) -> int:
    gap = (current.leader_tick_10ms - previous.leader_tick_10ms) & 0xFFFF
    return gap if 1 <= gap <= 20 else 1


def expand_missing_frames(frames: list[MotionFrame]) -> list[MotionFrame]:
    expanded: list[MotionFrame] = [frames[0]]
    for current in frames[1:]:
        previous = expanded[-1]
        gap = tick_gap(previous, current)
        for step in range(1, gap):
            expanded.append(
                MotionFrame(
                    host_ms=previous.host_ms + 10.0,
                    flags=previous.flags,
                    sequence=(previous.sequence + 1) & 0xFFFF,
                    linear_mm_s=previous.linear_mm_s,
                    angular_mrad_s=previous.angular_mrad_s,
                    leader_tick_10ms=(previous.leader_tick_10ms + 1) & 0xFFFF,
                )
            )
            previous = expanded[-1]
        expanded.append(current)
    return expanded


def trajectory_summary(frames: list[MotionFrame], linear_gain: float = 1.0,
                       angular_gain: float = 1.0) -> tuple[float, float, float]:
    distance_mm = 0.0
    angle_rad = 0.0
    duration_s = 0.0
    for index, frame in enumerate(frames):
        ticks = 1 if index == 0 else tick_gap(frames[index - 1], frame)
        dt = ticks * 0.01
        duration_s += dt
        if frame.running and not frame.emergency_stop:
            distance_mm += abs(frame.linear_mm_s * linear_gain) * dt
            angle_rad += frame.angular_mrad_s * angular_gain * dt / 1000.0
    return duration_s, distance_mm, math.degrees(angle_rad)


def command_ports(_: argparse.Namespace) -> int:
    ports = list(list_ports.comports())
    if not ports:
        print("No serial ports found.")
        return 1
    for item in ports:
        print(f"{item.device:8s}  {item.description}")
    return 0


def command_record(args: argparse.Namespace) -> int:
    parser = FrameParser()
    recorded: list[MotionFrame] = []
    recording = False
    deadline = time.monotonic() + args.timeout
    last_report = time.monotonic()
    start_host = time.monotonic()

    print(f"Listening on {args.port}, {BAUD} 8N1")
    print("Start the FIRST car. Recording begins at its first RUN frame.")
    print("Press the first-car stop button after the run; Ctrl+C also saves received data.")
    try:
        with serial.Serial(args.port, BAUD, timeout=0.05) as port:
            while time.monotonic() < deadline:
                data = port.read(max(1, port.in_waiting))
                now = time.monotonic()
                if data:
                    host_ms = (now - start_host) * 1000.0
                    for frame in parser.feed(data, host_ms):
                        if frame.running and not recording:
                            recording = True
                            print("RUN detected: trajectory recording started.")
                        if recording:
                            recorded.append(frame)
                            if frame.emergency_stop or not frame.running:
                                print("STOP detected: trajectory recording finished.")
                                deadline = 0.0
                                break
                if now - last_report >= 1.0:
                    if recorded:
                        last = recorded[-1]
                        print(
                            f"frames={len(recorded)} V={last.linear_mm_s} mm/s "
                            f"W={last.angular_mrad_s} mrad/s crc_bad={parser.crc_errors}"
                        )
                    elif not recording:
                        print("Waiting for RUN frames...")
                    last_report = now
    except KeyboardInterrupt:
        print("Recording interrupted by user; saving captured RUN frames.")

    if not recorded:
        print("No RUN trajectory was received; no file was written.", file=sys.stderr)
        return 2
    output = Path(args.output)
    save_recording(output, recorded, args.port,
                   parser.crc_errors, parser.discarded_bytes)
    duration, distance, angle = trajectory_summary(recorded)
    print(f"Summary: {duration:.2f} s, integrated path {distance:.0f} mm, net yaw {angle:.1f} deg")
    return 0


def command_inspect(args: argparse.Namespace) -> int:
    frames = load_recording(Path(args.input))
    duration, distance, angle = trajectory_summary(frames)
    run_frames = sum(frame.running for frame in frames)
    print(f"Frames       : {len(frames)} ({run_frames} RUN)")
    print(f"Duration     : {duration:.2f} s")
    print(f"Path integral: {distance:.0f} mm")
    print(f"Net yaw      : {angle:.1f} deg")
    print(f"Linear range : {min(f.linear_mm_s for f in frames)} .. {max(f.linear_mm_s for f in frames)} mm/s")
    print(f"Angular range: {min(f.angular_mrad_s for f in frames)} .. {max(f.angular_mrad_s for f in frames)} mrad/s")
    return 0


def scaled_i16(value: int, gain: float, limit: int) -> int:
    return max(-limit, min(limit, int(round(value * gain))))


def command_replay(args: argparse.Namespace) -> int:
    source = load_recording(Path(args.input))
    frames = expand_missing_frames(source)
    duration, distance, angle = trajectory_summary(
        frames, args.linear_gain, args.angular_gain
    )
    replay_duration = duration / args.motion_scale
    print(f"Trajectory : {len(frames)} frames")
    print(f"Expected   : {distance:.0f} mm path, {angle:.1f} deg net yaw")
    print(f"Replay time: {replay_duration:.2f} s at motion-scale {args.motion_scale:.2f}")
    print(f"Gains      : linear {args.linear_gain:.3f}, angular {args.angular_gain:.3f}")
    print("FIRST CAR MUST BE POWERED OFF. Lift the second car for the first trial.")
    if not args.yes:
        answer = input("Type RUN to begin the 3-second countdown: ").strip().upper()
        if answer != "RUN":
            print("Cancelled.")
            return 1

    sequence = 0
    tick = 0
    receive_buffer = bytearray()
    telemetry_lines: list[str] = []
    with serial.Serial(args.port, BAUD, timeout=0, write_timeout=0.2) as port:
        def drain_telemetry() -> None:
            waiting = port.in_waiting
            if waiting:
                receive_buffer.extend(port.read(waiting))
            while b"\n" in receive_buffer:
                raw_line, _, remainder = receive_buffer.partition(b"\n")
                receive_buffer[:] = remainder
                marker = raw_line.find(b"FOL,")
                if marker >= 0:
                    line = raw_line[marker:].decode("ascii", errors="ignore").strip()
                    telemetry_lines.append(line)
                    print(line)

        send_estop(port, sequence, tick)
        sequence += 20
        tick += 20
        for remaining in (3, 2, 1):
            print(f"Starting in {remaining}...")
            time.sleep(1.0)
        started = time.monotonic()
        next_send = started
        try:
            for index, frame in enumerate(frames):
                if frame.emergency_stop or not frame.running:
                    break
                linear = scaled_i16(
                    frame.linear_mm_s,
                    args.motion_scale * args.linear_gain,
                    args.max_linear,
                )
                angular = scaled_i16(
                    frame.angular_mrad_s,
                    args.motion_scale * args.angular_gain,
                    args.max_angular,
                )
                while True:
                    drain_telemetry()
                    remaining = next_send - time.monotonic()
                    if remaining <= 0:
                        break
                    time.sleep(min(remaining, 0.002))
                port.write(encode_frame(sequence, tick, FLAG_RUN, linear, angular))
                drain_telemetry()
                sequence = (sequence + 1) & 0xFFFF
                tick = (tick + 1) & 0xFFFF
                next_send = started + (index + 1) * 0.01 / args.motion_scale
                if index and index % 100 == 0:
                    print(f"Replay {index / len(frames) * 100:5.1f}%")
        except KeyboardInterrupt:
            print("Interrupted: sending emergency stop.")
        finally:
            send_estop(port, sequence, tick)
            telemetry_deadline = time.monotonic() + 0.5
            while time.monotonic() < telemetry_deadline:
                drain_telemetry()
                time.sleep(0.01)
            print("Emergency stop sent; replay finished.")
    if telemetry_lines:
        telemetry_path = Path(args.input).with_suffix(".replay_telemetry.txt")
        telemetry_path.write_text("\n".join(telemetry_lines) + "\n",
                                  encoding="utf-8")
        print(f"Follower telemetry saved: {telemetry_path.resolve()}")
    else:
        print("No follower telemetry received; replay control still completed.")
    return 0


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Record a first-car binary trajectory and replay it safely to the second car."
    )
    sub = parser.add_subparsers(dest="command", required=True)
    ports_parser = sub.add_parser("ports", help="list available COM ports")
    ports_parser.set_defaults(function=command_ports)

    record_parser = sub.add_parser("record", help="record one first-car RUN")
    record_parser.add_argument("--port", required=True, help="USB wireless serial port, e.g. COM8")
    record_parser.add_argument("--output", required=True, help="output JSON trajectory file")
    record_parser.add_argument("--timeout", type=float, default=120.0,
                               help="maximum waiting/recording time, default 120 s")
    record_parser.set_defaults(function=command_record)

    inspect_parser = sub.add_parser("inspect", help="summarize a saved trajectory")
    inspect_parser.add_argument("--input", required=True)
    inspect_parser.set_defaults(function=command_inspect)

    replay_parser = sub.add_parser("replay", help="replay to the second car")
    replay_parser.add_argument("--port", required=True, help="USB wireless serial port, e.g. COM8")
    replay_parser.add_argument("--input", required=True, help="recorded JSON trajectory")
    replay_parser.add_argument("--motion-scale", type=float, default=0.50,
                               help="0.25..1.00; slows both commands and time while preserving path")
    replay_parser.add_argument("--linear-gain", type=float, default=1.00,
                               help="distance calibration, allowed 0.50..1.50")
    replay_parser.add_argument("--angular-gain", type=float, default=1.20,
                               help="turn-angle calibration, allowed 0.50..2.00")
    replay_parser.add_argument("--max-linear", type=int, default=500)
    replay_parser.add_argument("--max-angular", type=int, default=7000)
    replay_parser.add_argument("--yes", action="store_true", help="skip typed RUN confirmation")
    replay_parser.set_defaults(function=command_replay)
    return parser


def validate_args(args: argparse.Namespace, parser: argparse.ArgumentParser) -> None:
    if args.command == "record" and not 5.0 <= args.timeout <= 600.0:
        parser.error("record --timeout must be 5..600 seconds")
    if args.command == "replay":
        if not 0.25 <= args.motion_scale <= 1.0:
            parser.error("--motion-scale must be 0.25..1.00")
        if not 0.50 <= args.linear_gain <= 1.50:
            parser.error("--linear-gain must be 0.50..1.50")
        if not 0.50 <= args.angular_gain <= 2.00:
            parser.error("--angular-gain must be 0.50..2.00")
        if not 50 <= args.max_linear <= 900:
            parser.error("--max-linear must be 50..900 mm/s")
        if not 200 <= args.max_angular <= 7000:
            parser.error("--max-angular must be 200..7000 mrad/s")


def main() -> int:
    parser = build_parser()
    args = parser.parse_args()
    validate_args(args, parser)
    try:
        return args.function(args)
    except (OSError, ValueError, serial.SerialException) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
