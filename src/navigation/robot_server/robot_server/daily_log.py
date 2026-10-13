#!/usr/bin/env python3
"""按本地日期追加服务输出，并清理超过三个自然日的日志。"""

import os
import re
import sys
from datetime import datetime, time, timedelta
from pathlib import Path


DATED_LOG = re.compile(
    r"^(?:xiaoxin|tauri_ros_service|log_localization_mapping|udp_tx|udp_rx)_"
    r"(\d{8})(?:_\d{4,6}(?:_\d{3})?)?\.log$"
)


def open_inodes():
    active = set()
    for process in Path("/proc").iterdir():
        if not process.name.isdigit():
            continue
        try:
            descriptors = (process / "fd").iterdir()
            for descriptor in descriptors:
                try:
                    info = descriptor.stat()
                    active.add((info.st_dev, info.st_ino))
                except OSError:
                    pass
        except OSError:
            pass
    return active


def cleanup(directory: Path, day):
    cutoff = day - timedelta(days=2)
    cutoff_timestamp = datetime.combine(cutoff, time.min).timestamp()
    active = open_inodes()

    for path in directory.glob("*.log"):
        match = DATED_LOG.fullmatch(path.name)
        if not match:
            continue
        try:
            file_day = datetime.strptime(match.group(1), "%Y%m%d").date()
            info = path.stat()
        except (OSError, ValueError):
            continue
        if file_day < cutoff and (info.st_dev, info.st_ino) not in active:
            path.unlink()

    ros_dir = directory / "ros"
    if ros_dir.is_dir():
        for path in ros_dir.rglob("*.log"):
            try:
                info = path.stat()
            except OSError:
                continue
            if info.st_mtime < cutoff_timestamp and (info.st_dev, info.st_ino) not in active:
                path.unlink()
        for path in sorted(ros_dir.rglob("*"), key=lambda item: len(item.parts), reverse=True):
            if path.is_dir():
                try:
                    path.rmdir()
                except OSError:
                    pass


def copy_logs(source, directory: Path, today=lambda: datetime.now().date()):
    directory.mkdir(parents=True, exist_ok=True)
    current_day = None
    output = None
    try:
        for line in source:
            day = today()
            if day != current_day:
                if output is not None:
                    output.close()
                current_day = day
                output = (directory / f"xiaoxin_{day:%Y%m%d}.log").open("ab", buffering=0)
                cleanup(directory, day)
            output.write(line)
    finally:
        if output is not None:
            output.close()


if __name__ == "__main__":
    copy_logs(sys.stdin.buffer, Path(sys.argv[1]))
