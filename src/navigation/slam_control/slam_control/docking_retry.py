"""Pure helpers for non-visual docking retry planning.

The final charger contact is not observable from wheel odometry alone.  This
module therefore only plans a bounded lateral search pattern; it deliberately
does not claim that odometry is an absolute charger-relative measurement.
"""


def retry_lane_target(retry_number, step_m, max_offset_m):
    """Return the bounded lateral lane target for a 1-based retry number.

    Pattern: +step, -step, +2*step, -2*step, ... bounded by max_offset.
    This keeps retries centered around the originally aligned lane instead of
    drifting monotonically to one side.
    """
    retry_number = max(1, int(retry_number))
    step = max(0.0, float(step_m))
    limit = max(0.0, float(max_offset_m))
    level = (retry_number + 1) // 2
    sign = 1.0 if retry_number % 2 == 1 else -1.0
    value = sign * level * step
    if limit > 0.0:
        value = max(-limit, min(limit, value))
    return value


def retry_shift_delta(current_offset_m, retry_number, step_m, max_offset_m):
    """Return incremental lateral motion needed to reach the retry lane."""
    target = retry_lane_target(retry_number, step_m, max_offset_m)
    return target - float(current_offset_m), target
