#!/usr/bin/env python3
import argparse
import json
import sqlite3
from collections import Counter
from pathlib import Path


def _event_from_text(text):
    start = text.find("{")
    if start < 0:
        return None
    try:
        data = json.loads(text[start:])
    except json.JSONDecodeError:
        return None
    return data if isinstance(data, dict) and data.get("event") else None


def _read_log_events(path):
    if not path:
        return []
    log_path = Path(path)
    if not log_path.exists():
        return []
    events = []
    for line in log_path.read_text(encoding="utf-8", errors="ignore").splitlines():
        event = _event_from_text(line)
        if event:
            events.append(event)
    return events


def _bag_db(path):
    if not path:
        return None
    bag_path = Path(path)
    if bag_path.is_file() and bag_path.suffix == ".db3":
        return bag_path
    if bag_path.is_dir():
        matches = sorted(bag_path.glob("*.db3"))
        if matches:
            return matches[0]
    return None


def _read_bag(bag):
    db_path = _bag_db(bag)
    if db_path is None:
        return [], Counter()

    try:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except Exception:
        return [], Counter()

    events = []
    nonzero = Counter()
    with sqlite3.connect(str(db_path)) as conn:
        topics = {
            row[0]: (row[1], row[2])
            for row in conn.execute("select id, name, type from topics")
        }
        msg_types = {}
        for _id, (_name, type_name) in topics.items():
            try:
                msg_types[type_name] = get_message(type_name)
            except Exception:
                pass
        for topic_id, data in conn.execute("select topic_id, data from messages"):
            topic_name, type_name = topics.get(topic_id, ("", ""))
            msg_type = msg_types.get(type_name)
            if msg_type is None:
                continue
            try:
                msg = deserialize_message(data, msg_type)
            except Exception:
                continue
            if topic_name == "/bypass_events":
                event = _event_from_text(getattr(msg, "data", ""))
                if event:
                    events.append(event)
            elif topic_name in {"/cmd_vel_nav", "/cmd_vel"}:
                vx = float(getattr(getattr(msg, "linear", None), "x", 0.0) or 0.0)
                if abs(vx) > 0.03:
                    nonzero[topic_name] += 1
    return events, nonzero


def evaluate(bag=None, log_file=None, controller="FollowPath", nav2_active=None):
    bag_events, nonzero = _read_bag(bag)
    events = bag_events + _read_log_events(log_file)
    event_counts = Counter(event.get("event") for event in events)
    reject_reasons = Counter(
        str(event.get("reason", "unknown"))
        for event in events
        if event.get("event") == "candidate_reject"
    )
    bt_goal_cancel_count = sum(
        1
        for event in events
        if event.get("event") == "nav_task_finish" and event.get("cancel_nav2")
    )
    return {
        "nav2_active": nav2_active,
        "controller": controller,
        "cmd_vel_nav_nonzero_vx_count": nonzero["/cmd_vel_nav"],
        "cmd_vel_nonzero_vx_count": nonzero["/cmd_vel"],
        "local_escape_cmd_count": event_counts["local_escape_cmd"],
        "search_enter_count": event_counts["search_enter"],
        "search_timeout_count": event_counts["search_timeout"],
        "bypass_supervisor_zero_count": sum(
            1
            for event in events
            if event.get("event") == "cmd_authority"
            and event.get("authority") == "bypass_supervisor_zero"
        ),
        "candidate_reject_count": event_counts["candidate_reject"],
        "candidate_reject_reasons": dict(sorted(reject_reasons.items())),
        "bt_goal_cancel_count": bt_goal_cancel_count,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag")
    parser.add_argument("--log", dest="log_file")
    parser.add_argument("--controller", default="FollowPath")
    parser.add_argument("--nav2-active", action="store_true", default=None)
    args = parser.parse_args()
    print(json.dumps(
        evaluate(args.bag, args.log_file, args.controller, args.nav2_active),
        ensure_ascii=False,
        sort_keys=True,
        indent=2,
    ))


if __name__ == "__main__":
    main()
