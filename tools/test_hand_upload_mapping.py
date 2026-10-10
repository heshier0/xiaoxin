#!/usr/bin/env python3
import re
from pathlib import Path

src = Path("src/hardware/robot_control_node/src/modbus_reg.h").read_text()


def reg(name: str) -> int:
    match = re.search(rf"#define\s+{name}\s+(0x[0-9A-Fa-f]+)", src)
    assert match, f"missing {name}"
    return int(match.group(1), 16)


assert reg("LEFT_HAND_ACTUAL_POS") == 0x0200
assert reg("RIGHT_HAND_ACTUAL_POS") == 0x0280
