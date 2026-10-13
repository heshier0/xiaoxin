import os
import tempfile
import sys
import unittest
from datetime import date, datetime
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1] / "src/navigation/robot_server"))
from robot_server.daily_log import copy_logs


class DailyLogTest(unittest.TestCase):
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
