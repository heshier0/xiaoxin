import math
from types import SimpleNamespace as NS

import pytest

from slam_control.recent_retrace import RecentForwardTrail, retrace_progress


def odom(x, y=0.0, yaw=0.0, stamp=100.0, frame='odom'):
    return NS(header=NS(stamp=NS(sec=int(stamp), nanosec=int(stamp % 1 * 1e9)), frame_id=frame),
              child_frame_id='base_link', pose=NS(pose=NS(position=NS(x=x, y=y),
              orientation=NS(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2)))))


def trail():
    result = RecentForwardTrail()
    for i in range(41):
        result.observe(odom(i * 0.01, stamp=100 + i * 0.1), 100 + i * 0.1, 100 + i * 0.1)
    return result


def test_recent_straight_trail_limits_distance_and_corridor():
    corridor = trail().corridor(104.1)
    assert corridor[1] == 0.25
    assert retrace_progress(corridor, (0.2, 0, 0)) == pytest.approx(0.2)
    assert retrace_progress(corridor, (0.2, 0.04, 0)) is None
    assert retrace_progress(corridor, (0.2, 0, 0.09)) is None


@pytest.mark.parametrize('change', ['gap', 'stale', 'jump', 'frame', 'turn', 'reverse', 'nan'])
def test_discontinuous_or_changed_trail_cannot_authorize_backup(change):
    result = trail()
    now = 105 if change == 'gap' else 104.1
    msg = odom(0.4, stamp=now)
    if change == 'stale':
        msg.header.stamp.sec -= 1
    elif change == 'jump':
        msg.pose.pose.position.x += 0.2
    elif change == 'frame':
        msg.header.frame_id = 'new_odom'
    elif change == 'turn':
        msg = odom(0.4, yaw=0.3, stamp=now)
    elif change == 'reverse':
        msg.pose.pose.position.x -= 0.02
    elif change == 'nan':
        msg.pose.pose.position.x = float('nan')
    result.observe(msg, now, now)
    assert result.corridor(now) is None


def test_stationary_history_expires_and_curve_cannot_be_used_as_straight_corridor():
    result = trail()
    assert result.corridor(105) is None
    for i in range(1, 185):
        now = 104 + i * 0.5
        result.observe(odom(0.4, stamp=now), now, now)
    assert result.corridor(now) is None
    result = RecentForwardTrail()
    for i in range(41):
        now = 100 + i * 0.1
        result.observe(odom(i * 0.01, yaw=i * 0.01, stamp=now), now, now)
    assert result.corridor(now) is None
