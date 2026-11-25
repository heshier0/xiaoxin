#!/usr/bin/env python3
"""按本地日期追加服务输出，汇总周期提示并按期限清理日志和录包。"""

import json
import os
import re
import shutil
import sys
from datetime import datetime, time, timedelta
from pathlib import Path
from time import monotonic
from robot_server.bag_recorder import recording_expired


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

    bag_directory = Path(os.environ.get("ROBOT_BAG_DIR") or directory)
    for path in bag_directory.glob("navbag_*"):
        if path.is_symlink() or not path.is_dir():
            continue
        try:
            manifest = json.loads((path / "recording.json").read_text(encoding="utf-8"))
            if (not isinstance(manifest, dict)
                    or manifest.get("owner") != "xiaoxin-nav-bag-v1"
                    or manifest.get("state") not in ("closed", "interrupted")):
                continue
            if not recording_expired(manifest, day):
                continue
            # 跨午夜的活动录制以及仍被进程打开的文件都不删除。
            if any((info.st_dev, info.st_ino) in active
                   for entry in path.rglob("*") if entry.is_file()
                   for info in [entry.stat()]):
                continue
            shutil.rmtree(path)
        except (OSError, ValueError, KeyError, TypeError, OverflowError):
            continue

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
    repeats = {}

    def flush_repeats():
        for key, record in repeats.items():
            if record['suppressed']:
                output.write(('[LOG_REPEAT] source=%s suppressed=%d\n' % (
                    key, record['suppressed'])).encode())
                record['suppressed'] = 0
    try:
        for line in source:
            day = today()
            if day != current_day:
                if output is not None:
                    flush_repeats()
                    output.close()
                current_day = day
                output = (directory / f"xiaoxin_{day:%Y%m%d}.log").open("ab", buffering=0)
                cleanup(directory, day)
                repeats = {}
            routine = None
            if b'[INFO' in line:
                if b'[amcl]: Requesting no-motion update' in line:
                    routine = 'amcl_nomotion'
                elif b'[smoother_server]: Received a path to smooth.' in line:
                    routine = 'smoother_path_received'
            if (b'ENCODER_SCALE_DIAGNOSTIC diagnostic_only=true' in line and
                    b'[ERROR' not in line and b'[FATAL' not in line):
                routine = 'encoder_scale_diagnostic'
            if routine is not None:
                # 仅对白名单周期提示汇总；编码器真实异常、其它警告和错误完整保留。
                now = monotonic()
                record = repeats.get(routine)
                if record is not None and now - record['time'] < 60.0:
                    record['suppressed'] += 1
                    continue
                if record is not None and record['suppressed']:
                    output.write(('[LOG_REPEAT] source=%s suppressed=%d\n' % (
                        routine, record['suppressed'])).encode())
                repeats[routine] = {'time': now, 'suppressed': 0}
            output.write(line)
    finally:
        if output is not None:
            flush_repeats()
            output.close()


if __name__ == "__main__":
    copy_logs(sys.stdin.buffer, Path(sys.argv[1]))
