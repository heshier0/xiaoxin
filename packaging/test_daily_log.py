import os
import json
import tempfile
import sys
import unittest
from datetime import date, datetime
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).parents[1] / "src/navigation/robot_server"))
from robot_server.daily_log import copy_logs


class DailyLogTest(unittest.TestCase):
    def test_bags_keep_only_today_and_protect_active_or_unowned_data(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            day = date(2026, 10, 19)
            yesterday = datetime(2026, 10, 18, 23, 59).timestamp()

            def make_bag(name, state='closed', started=yesterday, owner='xiaoxin-nav-bag-v1'):
                path = directory / name
                path.mkdir()
                (path / 'bag.db3').write_bytes(b'bag')
                (path / 'recording.json').write_text(json.dumps({
                    'owner': owner, 'state': state, 'started_at': started}))
                return path

            old = make_bag('navbag_yesterday')
            interrupted = make_bag('navbag_interrupted', state='interrupted')
            today = make_bag('navbag_today', started=datetime(2026, 10, 19).timestamp())
            active = make_bag('navbag_active', state='active')
            opened = make_bag('navbag_opened')
            foreign = make_bag('navbag_foreign', owner='other')
            invalid = make_bag('navbag_invalid')
            (invalid / 'recording.json').write_text('[]')
            link = directory / 'navbag_symlink'
            link.symlink_to(foreign, target_is_directory=True)
            with patch.dict(os.environ, {'ROBOT_BAG_DIR': str(directory)}):
                with (opened / 'bag.db3').open('rb'):
                    copy_logs([b'today\n'], directory, lambda: day)
                    self.assertTrue(opened.exists())
                copy_logs([b'again\n'], directory, lambda: day)
            self.assertFalse(old.exists())
            self.assertFalse(interrupted.exists())
            self.assertFalse(opened.exists())
            for path in [today, active, foreign, invalid, link]:
                self.assertTrue(path.exists())

    def test_bag_cleanup_honors_separate_bag_directory(self):
        with tempfile.TemporaryDirectory() as logs, tempfile.TemporaryDirectory() as bags:
            path = Path(bags) / 'navbag_yesterday'
            path.mkdir()
            (path / 'recording.json').write_text(json.dumps({
                'owner': 'xiaoxin-nav-bag-v1', 'state': 'closed',
                'started_at': datetime(2026, 10, 18).timestamp()}))
            with patch.dict(os.environ, {'ROBOT_BAG_DIR': bags}):
                copy_logs([b'today\n'], Path(logs), lambda: date(2026, 10, 19))
            self.assertFalse(path.exists())

    def test_restart_midnight_and_retention(self):
        with tempfile.TemporaryDirectory() as tmp:
            directory = Path(tmp)
            days = iter([date(2026, 10, 10), date(2026, 10, 11)])
            copy_logs([b'first\n', b'next\n'], directory, lambda: next(days))
            copy_logs([b'restart\n'], directory, lambda: date(2026, 10, 11))
            self.assertEqual((directory / 'xiaoxin_20261011.log').read_bytes(), b'next\nrestart\n')

            (directory / 'tauri_ros_service_20261010.log').write_bytes(b'old')
            (directory / 'log_localization_mapping_20261010_120000.log').write_bytes(b'old')
            active_log = directory / 'log_localization_mapping_20261010_120001.log'
            active_log.write_bytes(b'active')
            (directory / 'shutdown_info.log').write_bytes(b'keep')
            ros_dir = directory / 'ros'
            ros_dir.mkdir()
            ros_log = ros_dir / 'python3_123_456.log'
            ros_log.write_bytes(b'old')
            old = datetime(2026, 10, 10).timestamp()
            os.utime(ros_log, (old, old))

            with active_log.open('ab'):
                copy_logs([b'today\n'], directory, lambda: date(2026, 10, 13))
                self.assertTrue(active_log.exists())
            copy_logs([b'later\n'], directory, lambda: date(2026, 10, 14))
            self.assertFalse(active_log.exists())
            self.assertFalse((directory / 'xiaoxin_20261010.log').exists())
            self.assertFalse((directory / 'tauri_ros_service_20261010.log').exists())
            self.assertFalse((directory / 'log_localization_mapping_20261010_120000.log').exists())
            self.assertFalse(ros_log.exists())
            self.assertTrue((directory / 'shutdown_info.log').exists())
            self.assertFalse((directory / 'xiaoxin_20261011.log').exists())
            self.assertTrue((directory / 'xiaoxin_20261013.log').exists())
            self.assertTrue((directory / 'xiaoxin_20261014.log').exists())


if __name__ == '__main__':
    unittest.main()
