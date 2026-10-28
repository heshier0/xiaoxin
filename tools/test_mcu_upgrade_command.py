from pathlib import Path

import mcu_upgrade_command as ota


def test_sample_frame_matches_protocol_vector(tmp_path: Path):
    firmware = tmp_path / "Y25_cp.bin"
    # 构造与协议样例相同的长度和累加和，无需持有真实固件内容。
    data = bytearray(26472)
    data[:251] = bytes([255]) * 251
    data[251] = 229
    firmware.write_bytes(data)

    command = ota.build_command(firmware, "192.168.0.201", 8000)

    assert command.file_size == 26472
    assert command.firmware_checksum == 0xFAEA
    assert command.target == ota.Target(25, 2, (3, 4, 5))
    assert len(command.frame) == 111
    assert command.frame[:10] == bytes.fromhex("FE 00 01 01 10 03 00 00 30 60")
    assert command.frame[-3:] == bytes.fromhex("95 DC 32")
    assert command.registers[0:11] == (
        1, 0, 25, 0xFAEA, 0, 26472, 2, 3, 3, 4, 5
    )


def test_filename_mapping_and_rejections():
    assert ota.parse_target("Y17_l_cp.bin") == ota.Target(17, 1, (101, 102))
    assert ota.parse_target("y17_R_V2.BIN") == ota.Target(17, 3, (201, 202))
    assert ota.parse_target("Y15_release.bin") == ota.Target(15, 2, (1, 2))
    assert ota.parse_target("Y19_cp.bin") == ota.Target(19, 0, (1,))

    for invalid in ("Y17_cp.bin", "Y17_left_cp.bin", "Y23_cp.bin", "中文.bin"):
        try:
            ota.parse_target(invalid)
        except ValueError:
            pass
        else:
            raise AssertionError(f"应拒绝文件名: {invalid}")
