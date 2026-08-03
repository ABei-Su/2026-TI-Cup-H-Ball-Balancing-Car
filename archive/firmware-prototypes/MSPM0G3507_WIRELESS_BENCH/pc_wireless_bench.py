#!/usr/bin/env python3
"""PC-side benchmark for the MSPM0G3507 SeekFree wireless UART test firmware."""

import argparse
import statistics
import struct
import time

import serial

REQ_SYNC = b"\xA5\x5A"
RSP_SYNC = b"\x5A\xA5"
CMD_PING = 0x01
CMD_UPLOAD_ACK = 0x02
CMD_DOWNLOAD = 0x03
CMD_STATS = 0x04
CMD_UPLOAD_STREAM = 0x05
CMD_DOWNLOAD_BURST = 0x06


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for value in data:
        crc ^= value << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def make_packet(command: int, sequence: int, payload: bytes = b"") -> bytes:
    body = struct.pack("<BHH", command, sequence & 0xFFFF, len(payload)) + payload
    return REQ_SYNC + body + struct.pack("<H", crc16(body))


def read_exact(port: serial.Serial, count: int) -> bytes:
    result = bytearray()
    deadline = time.perf_counter() + port.timeout
    while len(result) < count:
        block = port.read(count - len(result))
        if block:
            result.extend(block)
            continue
        if time.perf_counter() >= deadline:
            raise TimeoutError(f"timeout: need {count}, got {len(result)} bytes")
    return bytes(result)


def read_packet(port: serial.Serial):
    matched = 0
    deadline = time.perf_counter() + port.timeout
    while time.perf_counter() < deadline:
        value = port.read(1)
        if not value:
            continue
        if value[0] == RSP_SYNC[matched]:
            matched += 1
            if matched == 2:
                break
        else:
            matched = 1 if value[0] == RSP_SYNC[0] else 0
    else:
        raise TimeoutError("response sync timeout")

    header = read_exact(port, 5)
    command, sequence, length = struct.unpack("<BHH", header)
    payload = read_exact(port, length)
    received_crc = struct.unpack("<H", read_exact(port, 2))[0]
    if crc16(header + payload) != received_crc:
        raise ValueError("response CRC mismatch")
    return command, sequence, payload


def transact(port, command, sequence, payload=b""):
    port.write(make_packet(command, sequence, payload))
    port.flush()
    return read_packet(port)


def percentile(values, fraction):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int((len(ordered) - 1) * fraction))]


def run_ping(port, count):
    samples = []
    failures = 0
    for seq in range(count):
        payload = struct.pack("<Q", time.perf_counter_ns())
        start = time.perf_counter_ns()
        try:
            cmd, returned_seq, returned = transact(port, CMD_PING, seq, payload)
            if cmd != (CMD_PING | 0x80) or returned_seq != seq or returned != payload:
                raise ValueError("ping response content mismatch")
            samples.append((time.perf_counter_ns() - start) / 1_000_000.0)
        except (TimeoutError, ValueError):
            failures += 1
    if samples:
        print(f"RTT: min={min(samples):.3f} ms avg={statistics.mean(samples):.3f} ms "
              f"p95={percentile(samples, 0.95):.3f} ms max={max(samples):.3f} ms")
    print(f"PING: success={len(samples)}/{count}, loss={failures / count * 100:.2f}%")


def run_upload_stop_wait(port, count, size):
    payload = bytes((i * 17 + 3) & 0xFF for i in range(size))
    success = 0
    start = time.perf_counter()
    for seq in range(count):
        try:
            cmd, returned_seq, reply = transact(port, CMD_UPLOAD_ACK, seq, payload)
            if cmd == (CMD_UPLOAD_ACK | 0x80) and returned_seq == seq and struct.unpack("<H", reply)[0] == size:
                success += 1
        except (TimeoutError, ValueError, struct.error):
            pass
    elapsed = time.perf_counter() - start
    useful = success * size
    print(f"UPLOAD stop/wait: {useful / elapsed / 1024:.2f} KiB/s, "
          f"success={success}/{count}, elapsed={elapsed:.3f}s")


def get_stats(port, sequence=0x7000):
    cmd, _, payload = transact(port, CMD_STATS, sequence)
    if cmd != (CMD_STATS | 0x80) or len(payload) != 28:
        raise ValueError("invalid stats response")
    names = ("valid", "crc_errors", "framing_errors", "rx_overflows",
             "stream_frames", "stream_bytes", "sequence_gaps")
    return dict(zip(names, struct.unpack("<7I", payload)))


def run_upload_stream(port, count, size):
    before = get_stats(port)
    payload = bytes((i * 29 + 7) & 0xFF for i in range(size))
    start = time.perf_counter()
    for seq in range(count):
        port.write(make_packet(CMD_UPLOAD_STREAM, seq, payload))
    port.flush()
    wire_elapsed = time.perf_counter() - start
    time.sleep(0.25)
    after = get_stats(port)
    frames = after["stream_frames"] - before["stream_frames"]
    byte_count = after["stream_bytes"] - before["stream_bytes"]
    gaps = after["sequence_gaps"] - before["sequence_gaps"]
    print(f"UPLOAD stream: sent={count}, received={frames}, useful={byte_count} bytes, "
          f"host-wire={count * size / wire_elapsed / 1024:.2f} KiB/s, "
          f"frame_loss={(count - frames) / count * 100:.2f}%, seq_gaps={gaps}, "
          f"crc_delta={after['crc_errors'] - before['crc_errors']}, "
          f"overflow_delta={after['rx_overflows'] - before['rx_overflows']}")


def run_download_burst(port, count, size):
    request = struct.pack("<HH", count, size)
    first_sequence = 0x4000
    port.write(make_packet(CMD_DOWNLOAD_BURST, first_sequence, request))
    port.flush()
    start = time.perf_counter()
    received = 0
    bad = 0
    for index in range(count):
        try:
            cmd, sequence, payload = read_packet(port)
            expected = bytes((index + i) & 0xFF for i in range(size))
            if cmd == (CMD_DOWNLOAD_BURST | 0x80) and sequence == ((first_sequence + index) & 0xFFFF) and payload == expected:
                received += 1
            else:
                bad += 1
        except (TimeoutError, ValueError):
            bad += 1
            break
    elapsed = time.perf_counter() - start
    print(f"DOWNLOAD stream: {received * size / elapsed / 1024:.2f} KiB/s, "
          f"valid={received}/{count}, bad_or_timeout={bad}, elapsed={elapsed:.3f}s")


def main():
    parser = argparse.ArgumentParser(description="SeekFree wireless UART benchmark")
    parser.add_argument("--port", required=True, help="USB wireless COM port, e.g. COM8")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--count", type=int, default=100)
    parser.add_argument("--size", type=int, default=128, choices=range(1, 513), metavar="1..512")
    parser.add_argument("--timeout", type=float, default=2.0)
    args = parser.parse_args()
    with serial.Serial(args.port, args.baud, timeout=args.timeout, write_timeout=args.timeout) as port:
        port.reset_input_buffer()
        port.reset_output_buffer()
        time.sleep(0.1)
        print(f"Testing {args.port} at {args.baud} baud, count={args.count}, payload={args.size}")
        run_ping(port, args.count)
        run_upload_stop_wait(port, args.count, args.size)
        run_upload_stream(port, args.count, args.size)
        run_download_burst(port, args.count, args.size)
        print("BOARD STATS:", get_stats(port))


if __name__ == "__main__":
    main()
