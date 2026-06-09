#!/usr/bin/env bash
set -euo pipefail

REMOTE_IP="${REMOTE_IP:-192.168.0.200}"
REMOTE_PORT="${REMOTE_PORT:-1234}"
SERVICE_NAME="${SERVICE_NAME:-xiaoxin.service}"
RX_TIMEOUT_SECONDS="${RX_TIMEOUT_SECONDS:-2.0}"
TARGET_SIDE="${1:-both}"

case "${TARGET_SIDE}" in
  right|left|both) ;;
  *)
    echo "Usage: $0 [right|left|both]"
    echo "  right: only send right wheel commands"
    echo "  left : only send left wheel commands"
    echo "  both : send right and left wheel commands (default)"
    exit 2
    ;;
esac

python3 - "$REMOTE_IP" "$REMOTE_PORT" "$TARGET_SIDE" "$RX_TIMEOUT_SECONDS" "$SERVICE_NAME" <<'PY'
import os
import subprocess
import socket
import sys
import time

remote_ip = sys.argv[1]
remote_port = int(sys.argv[2])
target_side = sys.argv[3]
rx_timeout_seconds = float(sys.argv[4])
service_name = sys.argv[5]

CHANNEL_NORMAL = 0xFE
CHANNEL_CHASSIS = 0x02
CHASSIS_MOTOR_PUSH_ENABLE = 0x011F
SIDE_GAP_SECONDS = 0.1

steps = [
    (
        "1",
        bytes.fromhex("01 06 00 10 00 02 09 ce"),
        bytes.fromhex("02 06 00 10 00 02 09 fd"),
        10,
    ),
    (
        "2",
        bytes.fromhex("01 06 00 10 00 01 49 cf"),
        bytes.fromhex("02 06 00 10 00 01 49 fc"),
        10,
    ),
    (
        "3",
        bytes.fromhex("01 06 00 10 00 03 c8 0e"),
        bytes.fromhex("02 06 00 10 00 03 c8 3d"),
        21,
    ),
    (
        "4",
        bytes.fromhex("01 06 00 10 00 04 89 cc"),
        bytes.fromhex("02 06 00 10 00 04 89 ff"),
        0,
    ),
]


def modbus_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc


def build_modbus_write_single(dev_addr: int, reg_addr: int, value: int) -> bytes:
    frame_without_crc = bytes(
        [
            dev_addr & 0xFF,
            0x06,
            (reg_addr >> 8) & 0xFF,
            reg_addr & 0xFF,
            (value >> 8) & 0xFF,
            value & 0xFF,
        ]
    )
    crc = modbus_crc16(frame_without_crc)
    return frame_without_crc + bytes([crc & 0xFF, (crc >> 8) & 0xFF])


def pack_udp_frame(channel: int, serial: int, payload: bytes) -> bytes:
    serial_lo = serial & 0xFF
    serial_hi = (serial >> 8) & 0xFF
    checksum = (channel + serial_lo + serial_hi + sum(payload)) & 0xFF
    return bytes([channel, serial_lo, serial_hi]) + payload + bytes([checksum])


def hex_dump(data: bytes) -> str:
    return " ".join(f"{byte:02x}" for byte in data)


def print_rx_packet(data: bytes, addr) -> None:
    print(f"  rx from {addr[0]}:{addr[1]} {len(data)} bytes: {hex_dump(data)}", flush=True)
    if len(data) >= 4:
        channel = data[0]
        serial_le = data[1] | (data[2] << 8)
        payload = data[3:-1]
        checksum = data[-1]
        expected = (channel + data[1] + data[2] + sum(payload)) & 0xFF
        checksum_state = "ok" if checksum == expected else f"bad expected={expected:02x}"
        print(
            f"  parsed: channel=0x{channel:02x} serial_le={serial_le} "
            f"payload={hex_dump(payload)} checksum={checksum_state}",
            flush=True,
        )


def wait_for_reply(sock: socket.socket, label: str) -> None:
    deadline = time.monotonic() + rx_timeout_seconds
    received = 0
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            break
        sock.settimeout(remaining)
        try:
            data, addr = sock.recvfrom(4096)
        except socket.timeout:
            break
        received += 1
        if received == 1:
            print(f"{label}: received reply packet(s)", flush=True)
        print_rx_packet(data, addr)

    if received == 0:
        print(f"{label}: no reply within {rx_timeout_seconds:.1f}s", flush=True)


def send_and_wait(sock: socket.socket, label: str, channel: int, serial: int, payload: bytes) -> int:
    frame = pack_udp_frame(channel, serial, payload)
    sock.sendto(frame, (remote_ip, remote_port))
    print(f"{label}: serial={serial} modbus={hex_dump(payload)}", flush=True)
    print(f"{label}: udp={hex_dump(frame)}", flush=True)
    wait_for_reply(sock, label)
    return (serial + 1) & 0xFFFF


sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
serial = 0

print(f"Stopping {service_name} before sending UDP commands...", flush=True)
stop_cmd = ["systemctl", "stop", service_name] if os.geteuid() == 0 else ["sudo", "systemctl", "stop", service_name]
subprocess.run(stop_cmd, check=True)

reporting_off = build_modbus_write_single(1, CHASSIS_MOTOR_PUSH_ENABLE, 0)
print("disable chassis motor reporting command from robot_control_node:", flush=True)
print("  RobotFoot::enable_foot_state_reporting(0)", flush=True)
print("  channel Normal=0xfe, id=1, reg=0x011f, value=0", flush=True)
print(f"  modbus={hex_dump(reporting_off)}", flush=True)
serial = send_and_wait(sock, "disable-reporting", CHANNEL_NORMAL, serial, reporting_off)

for step_name, right_payload, left_payload, sleep_after in steps:
    side_payloads = []
    if target_side in ("right", "both"):
        side_payloads.append(("right", right_payload))
    if target_side in ("left", "both"):
        side_payloads.append(("left", left_payload))

    for side_name, payload in side_payloads:
        serial = send_and_wait(sock, f"step {step_name} {side_name}", CHANNEL_CHASSIS, serial, payload)
        time.sleep(SIDE_GAP_SECONDS)

    if sleep_after > 0:
        print(f"sleep {sleep_after}s", flush=True)
        time.sleep(sleep_after)

print("wheel restart command sequence finished", flush=True)
PY
