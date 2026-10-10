# Lightweight navigation diagnostics

This is an opt-in recorder; it does **not** alter Nav2 motion control. Start it
from a separate shell or a dedicated systemd unit after sourcing the correct
ROS 2 Humble and workspace environments:

```bash
source /opt/ros/humble/setup.bash
source ~/robot_xiaoxin_ws/install/setup.bash
XIAOXIN_NAV_BAG_DIR=/data/xiaoxin_nav_bags bash tools/nav_diagnostics/record_nav_bag.sh
```

Requires rosbag2 MCAP support (`ros-humble-rosbag2-storage-mcap`). Inspect
`ros2 topic list -t` on the deployed robot: the three velocity topics in the
script are candidates and might need replacement with the *actual* upstream
and downstream Collision Monitor topics. Preserve robot log files separately:
rosbag does not capture standard Python/ROS console logging by default.

The recorder periodically removes **older completed runs** once the configured
retention threshold is crossed. It does not interrupt or truncate an active
run when only that run consumes the quota; provide adequate storage and an
external disk-space alert. The rosbag `--max-bag-size` flag only splits files,
not an overall maximum size.

Watchdog environment knobs (set in robot_server service environment):

- `XIAOXIN_NAV_STALL_TIMEOUT_SEC`: default 35, seconds without measurable
  decrease in Nav2 remaining path distance.
- `XIAOXIN_NAV_MAX_GOAL_SEC`: default 1200, absolute single-goal fallback.

Watchdog applies only to the standard single-goal Nav2 action wait, not docking
or final yaw alignment. The response to `GET /nav_state` now includes a
`navigation_detail` object with `reason`, `stalled_seconds`, and
`distance_remaining` whenever the watchdog has sampled feedback.

**Before deployment**: run unit/regression tests and a stationary robot test.
Check final yaw adjustment, long winding corridors, cancellation under
replanning, and behavior when feedback is temporarily absent. This change is
not a validated safety control; retain Collision Monitor and hardware E-stop.
