#!/usr/bin/env python3
import argparse
import json
import math
from pathlib import Path


def _event_from_line(line):
    start = line.find("{")
    if start < 0:
        return None
    try:
        data = json.loads(line[start:])
    except json.JSONDecodeError:
        return None
    return data if isinstance(data, dict) and data.get("event") else None


def _read_events(log_file=None):
    if not log_file:
        return []
    path = Path(log_file)
    if not path.exists():
        return []
    events = []
    for line in path.read_text(encoding="utf-8", errors="ignore").splitlines():
        event = _event_from_line(line)
        if event:
            events.append(event)
    return events


def _p95(values):
    values = sorted(v for v in values if isinstance(v, (int, float)) and math.isfinite(v))
    if not values:
        return 0.0
    idx = min(len(values) - 1, int(math.ceil(0.95 * len(values))) - 1)
    return values[idx]


def _bag_has_topic(bag_dir, topic):
    if not bag_dir:
        return False
    metadata = Path(bag_dir) / "metadata.yaml"
    if not metadata.exists():
        return False
    return topic in metadata.read_text(encoding="utf-8", errors="ignore")


def evaluate(bag=None, log_file=None):
    events = _read_events(log_file)
    triggers = [e for e in events if e.get("event") == "trigger"]
    early = [e for e in triggers if e.get("reason") == "early"]
    reached = [e for e in events if e.get("event") == "reached"]
    emergency = [e for e in events if e.get("event") == "emergency_front"]
    chain_start = [e for e in events if e.get("event") == "chain_start"]
    chain_success = [e for e in events if e.get("event") == "chain_success"]
    blocked_resume = 0
    blocked_seen = False
    failed_obstacle_seen = False
    failed_resume_with_obstacle = 0
    running_obstructed_pending = False
    running_obstructed_without_chain = 0
    for event in events:
        name = event.get("event")
        if name == "blocked_wait_enter":
            blocked_seen = True
            failed_obstacle_seen = False
            if running_obstructed_pending:
                running_obstructed_without_chain += 1
                running_obstructed_pending = False
        elif name == "resume_original_goal":
            if blocked_seen:
                blocked_resume += 1
            blocked_seen = False
            if failed_obstacle_seen:
                failed_resume_with_obstacle += 1
                failed_obstacle_seen = False
            if running_obstructed_pending:
                running_obstructed_without_chain += 1
                running_obstructed_pending = False
        elif name in {"blocked_wait_retry_same_pose", "retry_same_pose"}:
            blocked_seen = False
        elif name == "bypass_failed_with_obstacle":
            failed_obstacle_seen = True
        elif name == "bypass_failed_clear_resume":
            failed_obstacle_seen = False
        elif name == "running_obstructed":
            if running_obstructed_pending:
                running_obstructed_without_chain += 1
            running_obstructed_pending = True
        elif name == "chain_start":
            failed_obstacle_seen = False
            running_obstructed_pending = False
        elif name in {"chain_blocked_wait", "chain_reject", "reached", "chain_success"}:
            if running_obstructed_pending and name != "chain_reject":
                running_obstructed_without_chain += 1
                running_obstructed_pending = False
    if running_obstructed_pending:
        running_obstructed_without_chain += 1

    corridor_false_reject = 0
    for event in events:
        if event.get("event") != "reject_corridor":
            continue
        corridor = event.get("corridor") or {}
        if corridor.get("clear_by_ratio"):
            corridor_false_reject += 1
            continue
        free_ratio = corridor.get("free_ratio", 0.0)
        occupied_ratio = corridor.get("occupied_ratio", 1.0)
        min_scan_distance = corridor.get("min_scan_distance", 0.0)
        if (
            float(0.0 if free_ratio is None else free_ratio) >= 0.99 and
            float(1.0 if occupied_ratio is None else occupied_ratio) <= 0.01 and
            float(0.0 if min_scan_distance is None else min_scan_distance) >= 1.0
        ):
            corridor_false_reject += 1

    episodes = len(triggers)
    return {
        "episodes": episodes,
        "early_trigger_rate": (len(early) / episodes) if episodes else 0.0,
        "bypass_success_rate": (len(reached) / episodes) if episodes else 0.0,
        "emergency_abort_count": len(emergency),
        "chain_start_count": len(chain_start),
        "chain_success_count": len(chain_success),
        "failed_then_resume_original_with_obstacle_count": failed_resume_with_obstacle,
        "running_obstructed_without_chain_count": running_obstructed_without_chain,
        "corridor_false_reject_count": corridor_false_reject,
        "emergency_abort_consumed_quota": any(
            e.get("event") == "emergency_front" and e.get("success_count", 0) > 0
            for e in events),
        "blocked_wait_resumed_original_goal_count": blocked_resume,
        "scan_age_p95": _p95([e.get("scan_age") for e in events]),
        "stopfrontcenter_count": sum("StopFrontCenter" in json.dumps(e) for e in events),
        "stopnearwide_count": sum("StopNearWide" in json.dumps(e) for e in events),
        "bag_has_bypass_events": _bag_has_topic(bag, "/bypass_events"),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag")
    parser.add_argument("--log", dest="log_file")
    args = parser.parse_args()
    print(json.dumps(evaluate(args.bag, args.log_file), ensure_ascii=False, sort_keys=True, indent=2))


if __name__ == "__main__":
    main()
