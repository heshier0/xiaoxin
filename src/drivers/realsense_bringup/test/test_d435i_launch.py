import importlib.util
from pathlib import Path

import pytest


def _load_launch_module():
    launch_path = Path(__file__).resolve().parents[1] / 'launch' / 'd435i.launch.py'
    spec = importlib.util.spec_from_file_location('d435i_launch', launch_path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_parse_rs_enumerate_maps_usb_ports_to_serial_numbers():
    module = _load_launch_module()
    output = """
Device info:
    Name                          :     Intel RealSense D435I
    Serial Number                 :     243722071350
    Physical Port                 :     /sys/devices/pci0000:00/0000:00:14.0/usb8/8-1/8-1.2/8-1.2:1.0/video4linux/video0
    USB Port ID                   :     8-1.2

Device info:
    Name                          :     Intel RealSense D435I
    Serial Number                 :     243722073472
    Physical Port                 :     /sys/devices/pci0000:00/0000:00:14.0/usb8/8-1/8-1.4/8-1.4:1.0/video4linux/video2
    USB Port ID                   :     8-1.4
"""

    assert module._parse_rs_enumerate_devices(output) == {
        '8-1.2': '243722071350',
        '8-1.4': '243722073472',
    }


def test_normalize_realsense_physical_id_to_usb_port_id():
    module = _load_launch_module()

    assert module._normalize_usb_port_id('8-1.2-3') == '8-1.2'
    assert module._normalize_usb_port_id('8-1.4') == '8-1.4'


def test_resolve_camera_serials_reports_missing_configured_port():
    module = _load_launch_module()
    cameras = {
        'upper': {'usb_port_id': '8-1.2'},
        'lower': {'usb_port_id': '8-1.4'},
    }

    with pytest.raises(RuntimeError, match='upper.*8-1.2.*connected.*8-1.4'):
        module._resolve_camera_serials(cameras, {'8-1.4': '243722073472'})
