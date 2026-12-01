"""Compare observed PICO input with actual Apex wrist activity."""

from bisect import bisect_right
from collections import Counter, defaultdict
from datetime import datetime
import json
import math
import re
import statistics


SIDES = ("L", "R")
MATCH_SECONDS = .25
REVERSE_SECONDS = .8
PAIRED_SECONDS = .12
MOTION_SECONDS = 12
TOOL_LOG = re.compile(r"^(\S+).*?\[apex_ctag_wrist\]: ARM([01]) (.*)$")
TRIGGER = re.compile(r"trigger [\d.]+ requested (open|close)$")
START = re.compile(r"target (0|9000) start ACK (received|missing);")
PROGRESS = re.compile(r"target (0|9000) execution confirmed at")
TERMINAL = re.compile(r"(reached target|moved and stopped before endpoint) at (-?\d+)$")
STATE_EMPTY = re.compile(r"function=0x03 register=0x0401 received=0\b", re.I)


def timestamp(value):
    return datetime.fromisoformat(value.strip().replace(",", ".")).timestamp()


def topic_records(path):
    with path.open(encoding="utf-8") as stream:
        records = [json.loads(line) for line in stream if line.strip()]
    return sorted(((timestamp(record["time"]), record) for record in records), key=lambda row: row[0])


def window(folder, records, pico_online=False):
    markers = {row.get("event"): at for at, row in records}
    if "window_start" in markers:
        start = markers["window_start"]
        end = markers.get("window_end")
        if end is None:
            end = timestamp((folder / "ended.txt").read_text(encoding="utf-8"))
    else:
        start = timestamp((folder / "started.txt").read_text(encoding="utf-8"))
        end = timestamp((folder / "ended.txt").read_text(encoding="utf-8"))
    if end <= start:
        raise ValueError(f"{folder}: invalid observation window")
    if pico_online:
        connected = "info/vr_connected"
        at_start = False
        for at, row in records:
            if at > start:
                break
            at_start = row.get("last", {}).get(connected, at_start)
            if row.get("topic") == connected:
                at_start = row["value"]
        online = [(at, row["value"]) for at, row in records
                  if start < at < end and row.get("topic") == connected]
        online.insert(0, (start, at_start))
        first = next((index for index, (_, value) in enumerate(online) if value), None)
        if first is None:
            raise ValueError(f"{folder}: no observed PICO connection")
        start = online[first][0]
        end = next((at for at, value in online[first + 1:] if not value), end)
    return start, end


def input_edges(records, start, end):
    state = {}
    eligible = dict.fromkeys(SIDES, False)
    released = dict.fromkeys(SIDES, False)
    pressed = dict.fromkeys(SIDES, False)
    changed_at = dict.fromkeys(SIDES, start)
    exposure = Counter()
    edges = []
    enables = []
    for at, row in records:
        if at >= end:
            break
        topic = row.get("topic")
        if at <= start:
            state.update(row.get("last", {}))
        if topic is None and at != start:
            continue
        if topic:
            state[topic] = row["value"]
        if at < start:
            continue
        if topic in ("control/enableL", "control/enableR"):
            enables.append({"time": at, "side": topic[-1], "enabled": bool(row["value"])})
        modes = state.get("info/robot_state", [])
        for index, side in enumerate(SIDES):
            enable = state.get("control/enable" + side)
            trigger_topic = "control/gripperValue" + side
            value = state.get(trigger_topic)
            gate = bool(state.get("info/vr_connected") and enable and index < len(modes)
                        and modes[index] in (1, 2))
            if gate != eligible[side]:
                if eligible[side]:
                    exposure[side] += at - changed_at[side]
                changed_at[side] = at
                eligible[side] = gate
                pressed[side] = False
                released[side] = gate and value is not None and value <= .2
            if not gate or topic != trigger_topic:
                continue
            if value <= .2:
                released[side] = True
                if pressed[side]:
                    edges.append({"time": at, "side": side, "target": 0})
                pressed[side] = False
            elif value >= .8 and released[side] and not pressed[side]:
                edges.append({"time": at, "side": side, "target": 9000})
                pressed[side] = True
    for side in SIDES:
        if eligible[side]:
            exposure[side] += end - changed_at[side]
    return edges, enables, {side: round(exposure[side], 3) for side in SIDES}


def pattern_counts(edges):
    previous = {}
    quick = 0
    unpaired = {}
    paired = 0
    for edge in edges:
        side, target, at = edge["side"], edge["target"], edge["time"]
        earlier = previous.get(side)
        if earlier and earlier["target"] != target and at - earlier["time"] <= REVERSE_SECONDS:
            quick += 1
        previous[side] = edge
        other = ("R" if side == "L" else "L", target)
        if other in unpaired and at - unpaired[other] <= PAIRED_SECONDS:
            paired += 1
            del unpaired[other]
        else:
            unpaired[side, target] = at
    return {"near_simultaneous_pairs": paired, "quick_reversals": quick}


def apex_activity(path, start, end):
    requests, starts, pauses = [], [], []
    by_target = defaultdict(list)
    latest_start = {}
    suspended = {}
    heartbeat_timeouts = 0
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            words = line.split(maxsplit=1)
            if not words or not re.match(r"\d{4}-\d{2}-\d{2}T", words[0]):
                continue
            at = timestamp(words[0])
            if not start <= at < end:
                continue
            heartbeat_timeouts += "[VR_reader]" in line and "Heartbeat timeout" in line
            match = TOOL_LOG.match(line.rstrip())
            if not match:
                continue
            _, number, message = match.groups()
            side = SIDES[int(number)]
            if match := TRIGGER.fullmatch(message):
                target = 9000 if match[1] == "close" else 0
                request = {"time": at, "side": side, "target": target}
                requests.append(request)
                by_target[side, target].append(request)
            elif match := START.match(message):
                target, ack = int(match[1]), match[2]
                waiting = [r for r in by_target[side, target]
                           if "start" not in r and at - r["time"] <= MOTION_SECONDS]
                action = {"time": at, "side": side, "target": target, "ack": ack,
                          "request_match": "ambiguous" if len(waiting) > 1 else
                                           "matched" if waiting else "unmatched"}
                if waiting:
                    waiting[-1]["start"] = action
                    for earlier in waiting[:-1]:
                        earlier["superseded"] = True
                starts.append(action)
                latest_start[side] = action
            elif match := PROGRESS.match(message):
                action = latest_start.get(side)
                if action and action["target"] == int(match[1]) and at - action["time"] <= MOTION_SECONDS:
                    action.setdefault("confirmed_at", at)
            elif match := TERMINAL.fullmatch(message):
                action = latest_start.get(side)
                if action and at - action["time"] <= MOTION_SECONDS:
                    action.update(outcome=match[1], position=int(match[2]), terminal_at=at)
            elif message.startswith("suspended:"):
                previous = suspended.get(side)
                if previous is not None:
                    previous["end"] = at
                    previous["closed_by"] = "new_suspend"
                pause = {"time": at, "end": end, "side": side,
                         "closed_by": "window_end", "status_empty": bool(STATE_EMPTY.search(message)),
                         "reason": message}
                pauses.append(pause)
                suspended[side] = pause
            elif message.startswith("recovered on check"):
                pause = suspended.pop(side, None)
                if pause is not None:
                    pause.update(end=at, closed_by="recovered")
    return requests, starts, pauses, heartbeat_timeouts


def match_inputs(edges, requests, pauses):
    pending = defaultdict(list)
    for request in requests:
        pending[request["side"], request["target"]].append(request)
    for edge in edges:
        choices = pending[edge["side"], edge["target"]]
        match = min((r for r in choices if abs(r["time"] - edge["time"]) <= MATCH_SECONDS),
                    key=lambda r: abs(r["time"] - edge["time"]), default=None)
        if match:
            choices.remove(match)
            edge["accepted"] = match
        elif any(p["side"] == edge["side"] and p["time"] <= edge["time"] < p["end"] for p in pauses):
            edge["unaccepted"] = "during_suspend"
        else:
            edge["unaccepted"] = "without_matching_request"


def has_hold_feedback(action, samples):
    if (action.get("outcome") != "moved and stopped before endpoint"
            or action["target"] != 9000):
        return False
    return any(abs(at - action["terminal_at"]) <= .6 and abs(pos - action["position"]) <= 20
               and 20 < pos < 8900 and speed == 0 and status & 4 and status & 8
               and fault == 0 and not (alarm & ~0x1000)
               for at, (pos, speed, status, fault, alarm) in samples[action["side"]])


def latency(values):
    values = sorted(values)
    if not values:
        return {"samples": 0, "median_s": None, "p95_s": None, "max_s": None}
    return {"samples": len(values), "median_s": round(statistics.median(values), 3),
            "p95_s": round(values[math.ceil(.95 * len(values)) - 1], 3),
            "max_s": round(values[-1], 3)}


def pauses_with_grip(records, pauses):
    topics = ("info/vr_connected", "control/enableL", "control/enableR")
    changes = {topic: ([], []) for topic in topics}
    for at, row in records:
        topic = row.get("topic")
        if topic in changes:
            times, values = changes[topic]
            times.append(at)
            values.append(bool(row["value"]))
        elif row.get("event") == "window_start":
            for key, value in row.get("last", {}).items():
                if key in changes:
                    times, values = changes[key]
                    times.append(at)
                    values.append(bool(value))

    def enabled(topic, at):
        times, values = changes[topic]
        index = bisect_right(times, at)
        return bool(index and values[index - 1])

    return [pause for pause in pauses if enabled(topics[0], pause["time"])
            and any(enabled(topic, pause["time"]) for topic in topics[1:])]


def analyze(folder, pico_online=False):
    records = topic_records(folder / "topics.jsonl")
    start, end = window(folder, records, pico_online=pico_online)
    edges, enables, exposure = input_edges(records, start, end)
    requests, starts, pauses, timeouts = apex_activity(folder / "apex.log", start, end)
    match_inputs(edges, requests, pauses)
    samples = defaultdict(list)
    for at, row in records:
        topic = row.get("topic", "")
        if start <= at < end and topic in ("info/wrist485_L", "info/wrist485_R") and len(row["value"]) == 5:
            samples[topic[-1]].append((at, row["value"]))
    for action in starts:
        if has_hold_feedback(action, samples):
            action["loaded_hold"] = True
    duration = end - start
    status_pauses = [row for row in pauses if row["status_empty"]]
    active_status_pauses = pauses_with_grip(records, status_pauses)
    ack_missing = sum(a["ack"] == "missing" for a in starts)
    confirmed = [a for a in starts if "confirmed_at" in a]
    metrics = {
        "duration_s": round(duration, 3),
        "side_enabled_s": exposure,
        "observed_edges": len(edges),
        "edges_by_side": {side: sum(e["side"] == side for e in edges) for side in SIDES},
        **pattern_counts(edges),
        "apex_requests": len(requests),
        "edges_without_apex_request": dict(Counter(e["unaccepted"] for e in edges if "unaccepted" in e)),
        "apex_requests_without_start": sum("start" not in r and not r.get("superseded") for r in requests),
        "superseded_same_target_requests": sum(r.get("superseded", False) for r in requests),
        "starts": len(starts),
        "start_ack_missing": ack_missing,
        "start_ack_missing_percent": round(100 * ack_missing / len(starts), 2) if starts else None,
        "confirmed_motions": len(confirmed),
        "confirmed_motions_per_edge_percent": round(100 * len(confirmed) / len(edges), 2) if edges else None,
        "endpoints_confirmed": sum(a.get("outcome") == "reached target" for a in confirmed),
        "loaded_holds_confirmed": sum(a.get("loaded_hold", False) for a in starts),
        "motion_confirmation_latency": latency(a["confirmed_at"] - r["time"] for r in requests
            if (a := r.get("start")) and a["request_match"] == "matched" and "confirmed_at" in a),
        "ambiguous_or_unmatched_starts": sum(a["request_match"] != "matched" for a in starts),
        "status_empty_suspensions": len(status_pauses),
        "status_empty_suspensions_per_min": round(60 * len(status_pauses) / duration, 3),
        "status_empty_suspension_side_s": round(sum(p["end"] - p["time"] for p in status_pauses), 3),
        "status_empty_suspensions_by_side": {side: sum(p["side"] == side for p in status_pauses) for side in SIDES},
        "longest_status_empty_suspend_s": round(max((p["end"] - p["time"] for p in status_pauses), default=0), 3),
        "status_empty_with_grip": len(active_status_pauses),
        "status_empty_with_grip_by_side": {side: sum(p["side"] == side for p in active_status_pauses) for side in SIDES},
        "status_empty_with_grip_side_s": round(sum(p["end"] - p["time"] for p in active_status_pauses), 3),
        "longest_status_empty_with_grip_s_by_side": {
            side: round(max((p["end"] - p["time"] for p in active_status_pauses if p["side"] == side), default=0), 3)
            for side in SIDES},
        "suspensions_open_at_end": sum(p["closed_by"] == "window_end" for p in pauses),
        "pico_heartbeat_timeouts": timeouts,
    }
    return {"start": start, "end": end, "metrics": metrics, "edges": edges, "enables": enables, "requests": requests,
            "starts": starts, "suspensions": pauses}


def scenario(record):
    return [{"at_s": round(edge["time"] - record["start"], 3), "side": edge["side"],
             "target": edge["target"],
             "loaded_hold": edge.get("accepted", {}).get("start", {}).get("loaded_hold", False)}
            for edge in record["edges"]]
