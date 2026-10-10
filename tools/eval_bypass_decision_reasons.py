#!/usr/bin/env python3
import argparse
import json
from collections import Counter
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


def evaluate(log_file=None):
    events = _read_events(log_file)
    skip_reasons = Counter(
        str(event.get("reason"))
        for event in events
        if event.get("event") == "skip" and event.get("reason")
    )
    return {
        "bypass_event_count": len(events),
        "skip_reasons": dict(sorted(skip_reasons.items())),
        "search_enter_count": sum(event.get("event") == "search_enter" for event in events),
        "search_candidate_found_count": sum(
            event.get("event") == "search_candidate_found" for event in events),
        "trigger_count": sum(event.get("event") == "trigger" for event in events),
        "start_count": sum(event.get("event") == "start" for event in events),
        "chain_start_count": sum(event.get("event") == "chain_start" for event in events),
        "long_low_velocity_segments": [],
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--log", dest="log_file")
    args = parser.parse_args()
    print(json.dumps(evaluate(args.log_file), ensure_ascii=False, sort_keys=True, indent=2))


if __name__ == "__main__":
    main()
