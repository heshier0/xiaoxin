# Early Spin Recovery Design

## Goal

Reduce the time spent stopped at narrow doorways when RPP repeatedly reports a projected collision, using only existing Nav2 behaviors and controllers.

## Scope

- Apply to regular single-pose and multi-pose navigation.
- Keep the current RPP controller, planner, collision checks, footprint, and outer recovery fallbacks.
- Do not enable the disabled custom doorway scene logic.
- Preserve all unrelated working-tree changes.

## Behavior

1. Reduce `controller_server.failure_tolerance` from 4.0 seconds to 2.0 seconds in both regular Nav2 parameter files.
2. Replace the first controller-level backup in `single.xml` and `multiple.xml` with an early small-spin fallback:
   - clear local and global costmaps;
   - try a `+0.20 rad` spin;
   - if that spin is rejected by collision checking, try `-0.20 rad`;
   - clear the local costmap again;
   - wait 0.2 seconds, then let the tree replan and follow the path again.
3. Retain the outer recovery tree, including backup, as the later fallback.

The two spin directions are ordered deliberately: `+0.20 rad` reproduced the successful field recovery on 2026-07-01, while `-0.20 rad` handles a blocked positive rotation without adding a new direction-selection node.

## Safety

- Existing Spin collision prediction remains authoritative; an unsafe rotation fails and falls through to the opposite direction.
- RPP projected-collision checking remains enabled.
- No footprint, inflation, sensor, or collision-monitor thresholds change.
- A 2.0-second controller tolerance still absorbs brief sensor or costmap transients before recovery starts.

## Verification

Add one XML/YAML regression test that verifies, for both regular navigation modes:

- `failure_tolerance` is 2.0 seconds;
- controller recovery contains `+0.20` then `-0.20` spin alternatives;
- the old controller-level backup is absent;
- local costmap clearing follows the spin fallback;
- the outer backup recovery remains available.

Then run the focused test, parse both XML files, build the affected `slam_control` package, and perform a controlled doorway trial on the robot after deployment approval.
