# RealSense Partial Availability Design

## Goal

When `camera:=all`, launch every connected RealSense camera under the role
assigned to its physical USB port, even if another configured camera is absent.

## Behavior

- `camera:=all|dual|both`: skip missing configured ports with a warning and
  launch every resolved camera.
- `camera:=upper|lower`: keep strict validation and fail if that requested
  camera is absent.
- No selected camera connected: fail instead of producing an apparently
  successful launch with no camera.
- Preserve serial-number binding and the existing delay between two cameras.

## Implementation

Keep `_resolve_camera_serials()` responsible only for matching connected ports.
It returns resolved roles and does not fail for a missing role. `_launch_setup()`
applies strictness based on the requested mode, logs skipped roles, and builds
actions only for resolved roles.

## Verification

Update the existing launch tests to cover one lower camera in `all` mode,
strict failure for an explicitly requested missing camera, and failure when no
selected camera is connected.
