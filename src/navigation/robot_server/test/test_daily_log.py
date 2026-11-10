import io
from datetime import date

from robot_server import daily_log


def test_nomotion_info_is_throttled_without_hiding_other_messages(tmp_path, monkeypatch):
    ticks = iter([0.0, 5.0, 59.0, 60.0])
    monkeypatch.setattr(daily_log, 'monotonic', lambda: next(ticks))
    monkeypatch.setattr(daily_log, 'cleanup', lambda *_args: None)
    routine = b'[bash-2] [INFO 2026-11-09 17:14:38.388] [amcl]: Requesting no-motion update\n'
    warning = b'[WARN] [amcl]: Requesting no-motion update\n'
    error = b'[ERROR] [amcl]: TF unavailable\n'
    other_info = b'[INFO] [amcl]: Setting pose\n'
    daily_log.copy_logs(
        io.BytesIO(routine * 3 + warning + error + other_info + routine),
        tmp_path, today=lambda: date(2026, 11, 9))
    assert (tmp_path / 'xiaoxin_20261109.log').read_bytes() == (
        routine + warning + error + other_info + routine)


def test_first_nomotion_info_of_new_day_is_kept(tmp_path, monkeypatch):
    monkeypatch.setattr(daily_log, 'monotonic', lambda: 0.0)
    monkeypatch.setattr(daily_log, 'cleanup', lambda *_args: None)
    days = iter([date(2026, 11, 9), date(2026, 11, 10)])
    routine = b'[INFO] [amcl]: Requesting no-motion update\n'
    daily_log.copy_logs(io.BytesIO(routine * 2), tmp_path, today=lambda: next(days))
    assert (tmp_path / 'xiaoxin_20261109.log').read_bytes() == routine
    assert (tmp_path / 'xiaoxin_20261110.log').read_bytes() == routine
