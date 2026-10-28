#!/usr/bin/env python3
"""离线生成并解析小新 MCU 升级 UDP 指令，不发送任何网络数据。"""

import argparse
from dataclasses import dataclass
from pathlib import Path


MAX_NAME_BYTES = 31
DEVICE_ID_SLOTS = 8
TEXT_FIELD_BYTES = 32


@dataclass(frozen=True)
class Target:
    device_type: int
    port: int
    device_ids: tuple[int, ...]


@dataclass(frozen=True)
class Command:
    target: Target
    file_name: str
    file_size: int
    firmware_checksum: int
    server_host: str
    server_port: int
    serial: int
    registers: tuple[int, ...]
    modbus_crc: int
    outer_checksum: int
    frame: bytes


def parse_target(file_name: str) -> Target:
    """按照 robot_control_node 当前文件名规则返回唯一升级目标。"""
    try:
        encoded = file_name.encode("ascii")
    except UnicodeEncodeError as error:
        raise ValueError("文件名必须是 ASCII") from error
    if not encoded or len(encoded) > MAX_NAME_BYTES:
        raise ValueError("文件名长度必须为 1-31 字节")

    name = file_name.lower()
    if not name.endswith(".bin"):
        raise ValueError("固件扩展名必须是 .bin")

    mappings = (
        ("y17_l_", Target(17, 1, (101, 102))),
        ("y17_r_", Target(17, 3, (201, 202))),
        ("y18_l_", Target(18, 1, (103, 104))),
        ("y18_r_", Target(18, 3, (203, 204))),
        ("y02_l_", Target(2, 1, (2,))),
        ("y02_r_", Target(2, 3, (1,))),
        ("y19_", Target(19, 0, (1,))),
        ("y15_", Target(15, 2, (1, 2))),
        ("y25_", Target(25, 2, (3, 4, 5))),
    )
    for prefix, target in mappings:
        if name.startswith(prefix) and len(name) > len(prefix) + len(".bin"):
            return target
    raise ValueError(f"不支持或无法确定串口的固件名: {file_name}")


def additive_checksum(data: bytes) -> int:
    return sum(data) & 0xFFFF


def modbus_crc16(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc >> 1) ^ 0xA001) if crc & 1 else crc >> 1
    return crc


def u16(value: int) -> bytes:
    if not 0 <= value <= 0xFFFF:
        raise ValueError(f"16 位数值越界: {value}")
    return value.to_bytes(2, "big")


def padded_ascii(value: str, field_name: str) -> bytes:
    try:
        encoded = value.encode("ascii")
    except UnicodeEncodeError as error:
        raise ValueError(f"{field_name} 必须是 ASCII") from error
    if not encoded or len(encoded) >= TEXT_FIELD_BYTES:
        raise ValueError(f"{field_name} 长度必须为 1-31 字节")
    return encoded.ljust(TEXT_FIELD_BYTES, b"\x00")


def build_command(
    firmware_path: Path,
    server_host: str = "192.168.0.201",
    server_port: int = 4333,
    serial: int = 1,
) -> Command:
    path = firmware_path.expanduser().resolve()
    if not path.is_file():
        raise ValueError(f"固件文件不存在: {path}")
    file_name = path.name
    target = parse_target(file_name)
    firmware = path.read_bytes()
    if not firmware:
        raise ValueError("固件文件不能为空")
    if len(firmware) > 0xFFFFFFFF:
        raise ValueError("固件文件不能超过 4 GiB")
    if not 0 <= serial <= 0xFFFF:
        raise ValueError("流水号必须为 0-65535")

    checksum = additive_checksum(firmware)
    register_data = bytearray()
    register_data += u16(1)  # 0x300：启动升级
    register_data += u16(0)  # 0x301：初始进度
    register_data += u16(target.device_type)
    register_data += u16(checksum)
    register_data += u16(len(firmware) >> 16)
    register_data += u16(len(firmware) & 0xFFFF)
    register_data += u16(target.port)
    register_data += u16(len(target.device_ids))
    for device_id in target.device_ids:
        register_data += u16(device_id)
    for _ in range(DEVICE_ID_SLOTS - len(target.device_ids)):
        register_data += u16(0)
    register_data += u16(server_port)
    register_data += padded_ascii(server_host, "服务器地址")
    register_data += padded_ascii(file_name, "固件文件名")
    if len(register_data) != 98:
        raise AssertionError(f"寄存器映像长度错误: {len(register_data)}")

    # STM32 兼容格式：头部仍声明 48 个寄存器/96 字节，实际追加 98 字节。
    modbus = bytearray.fromhex("01 10 03 00 00 30 60")
    modbus += register_data
    crc = modbus_crc16(modbus)
    modbus += crc.to_bytes(2, "little")

    frame = bytearray((0xFE,))
    frame += serial.to_bytes(2, "big")
    frame += modbus
    outer_checksum = sum(frame) & 0xFF
    frame.append(outer_checksum)
    if len(frame) != 111:
        raise AssertionError(f"整帧长度错误: {len(frame)}")

    registers = tuple(
        int.from_bytes(register_data[index:index + 2], "big")
        for index in range(0, len(register_data), 2)
    )
    return Command(
        target=target,
        file_name=file_name,
        file_size=len(firmware),
        firmware_checksum=checksum,
        server_host=server_host,
        server_port=server_port,
        serial=serial,
        registers=registers,
        modbus_crc=crc,
        outer_checksum=outer_checksum,
        frame=bytes(frame),
    )


def hex_bytes(data: bytes) -> str:
    return " ".join(f"{byte:02X}" for byte in data)


def register_description(address: int, value: int, command: Command) -> str:
    descriptions = {
        0x300: "升级命令：1=启动",
        0x301: "初始进度：0",
        0x302: f"设备类型：Y{value:02d}",
        0x303: "固件 16 位累加和",
        0x304: "文件长度高 16 位",
        0x305: "文件长度低 16 位",
        0x306: {0: "升级串口：0=STM32 本机", 1: "升级串口：1=左臂",
                2: "升级串口：2=底盘", 3: "升级串口：3=右臂"}.get(
            value, "升级串口"
        ),
        0x307: "目标设备数量",
        0x310: "HTTP 端口",
    }
    if address in descriptions:
        return descriptions[address]
    if 0x308 <= address <= 0x30F:
        slot = address - 0x308
        return f"设备地址槽 {slot + 1}" + ("（未使用）" if value == 0 else "")
    if 0x311 <= address <= 0x320:
        offset = (address - 0x311) * 2
        raw = command.server_host.encode("ascii").ljust(32, b"\x00")[offset:offset + 2]
        return f"服务器地址[{offset}:{offset + 2}] ASCII={raw.rstrip(bytes((0,))).decode('ascii')!r}"
    if 0x321 <= address <= 0x330:
        offset = (address - 0x321) * 2
        raw = command.file_name.encode("ascii").ljust(32, b"\x00")[offset:offset + 2]
        return f"固件名[{offset}:{offset + 2}] ASCII={raw.rstrip(bytes((0,))).decode('ascii')!r}"
    return ""


def print_command(command: Command) -> None:
    port_names = {0: "STM32 本机", 1: "左臂", 2: "底盘", 3: "右臂"}
    print("=" * 78)
    print("MCU 升级指令字段")
    print("=" * 78)
    print(f"固件文件名       : {command.file_name}")
    print(f"固件大小         : {command.file_size} bytes (0x{command.file_size:08X})")
    print(f"固件累加和       : 0x{command.firmware_checksum:04X}")
    print(f"设备类型         : {command.target.device_type}")
    print(f"升级串口         : {command.target.port} ({port_names[command.target.port]})")
    print(f"设备地址         : {list(command.target.device_ids)}")
    print(f"HTTP 地址        : http://{command.server_host}:{command.server_port}/{command.file_name}")
    print(f"流水号           : 0x{command.serial:04X}")
    print(f"Modbus CRC       : 0x{command.modbus_crc:04X}，帧内低字节在前")
    print(f"外层累加和       : 0x{command.outer_checksum:02X}")
    print(f"整帧长度         : {len(command.frame)} bytes")

    print("\n" + "=" * 78)
    print("寄存器顺序（每个寄存器 2 字节，大端）")
    print("=" * 78)
    for index, value in enumerate(command.registers):
        address = 0x300 + index
        raw = value.to_bytes(2, "big")
        print(
            f"0x{address:03X}  {hex_bytes(raw):5s}  0x{value:04X}  "
            f"{register_description(address, value, command)}"
        )

    print("\n" + "=" * 78)
    print("帧结构")
    print("=" * 78)
    print(f"UDP 帧头+流水号  : {hex_bytes(command.frame[0:3])}")
    print(f"Modbus 头        : {hex_bytes(command.frame[3:10])}")
    print(f"寄存器映像       : {hex_bytes(command.frame[10:108])}")
    print(f"Modbus CRC       : {hex_bytes(command.frame[108:110])}")
    print(f"外层累加和       : {hex_bytes(command.frame[110:111])}")
    print("\n完整 111 字节 UDP 指令：")
    print(hex_bytes(command.frame))


def main() -> int:
    parser = argparse.ArgumentParser(description="离线生成小新 MCU 升级 UDP 指令")
    parser.add_argument("firmware", nargs="?", help="固件 BIN 文件路径；省略时交互输入")
    parser.add_argument("--host", default="192.168.0.201", help="STM32 可访问的 HTTP 主机/IP")
    parser.add_argument("--port", type=int, default=4333, help="HTTP 端口，默认 4333")
    parser.add_argument("--serial", type=lambda value: int(value, 0), default=1,
                        help="UDP 流水号，支持十进制或 0x 前缀，默认 1")
    args = parser.parse_args()
    firmware = args.firmware or input("请输入固件 BIN 文件路径: ").strip()
    try:
        command = build_command(Path(firmware), args.host, args.port, args.serial)
        print_command(command)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
