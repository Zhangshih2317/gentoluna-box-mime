"""Read-only recorder for a supervised Apex gripper retry on Luna."""

import argparse
import json
import time
from datetime import datetime

import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Int16MultiArray, Int32MultiArray


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=1800)
    parser.add_argument("--wait-ready", type=float, default=0,
                        help="Seconds to wait for live PICO, impedance and both grippers open")
    options = parser.parse_args()
    if not 0 < options.seconds <= 1800 or not 0 <= options.wait_ready <= 300:
        parser.error("invalid capture or readiness duration")

    rclpy.init()
    node = rclpy.create_node("ctag_retry_observer")
    topics = {"info/vr_connected": Bool, "info/robot_state": Int16MultiArray}
    for side in ("L", "R"):
        topics["control/enable" + side] = Bool
        topics["control/gripperValue" + side] = Float32
        topics["info/wrist485_" + side] = Int32MultiArray
    values, last_seen = {}, {}

    def emit(event):
        print(json.dumps({"time": datetime.now().astimezone().isoformat(timespec="milliseconds"),
                          **event}, separators=(",", ":")), flush=True)

    def receive(topic, message):
        value = message.data
        if hasattr(value, "tolist"):
            value = value.tolist()
        if values.get(topic) != value:
            emit({"topic": topic, "value": value})
        values[topic] = value
        last_seen[topic] = time.monotonic()

    def ready(now):
        robot = values.get("info/robot_state", [])
        if (robot[:2] != [2, 2] or not values.get("info/vr_connected")
                or now - last_seen.get("info/robot_state", -1e9) > .5
                or now - last_seen.get("info/vr_connected", -1e9) > 1.5):
            return False
        for side in ("L", "R"):
            name = "info/wrist485_" + side
            enable = "control/enable" + side
            feedback = values.get(name, [])
            if (len(feedback) < 5 or abs(feedback[0]) > 20 or feedback[1] or
                    not feedback[2] & 4 or any(feedback[3:5])
                    or now - last_seen.get(name, -1e9) > 1.5
                    or values.get(enable) is not False or now - last_seen.get(enable, -1e9) > .3):
                return False
        return True

    for topic, kind in topics.items():
        node.create_subscription(kind, topic, lambda m, t=topic: receive(t, m),
                                 qos_profile_sensor_data)
    try:
        wait_until = time.monotonic() + options.wait_ready
        started = None
        next_summary = 0
        emit({"event": "observer_ready"})
        while rclpy.ok():
            now = time.monotonic()
            if started is None:
                if not options.wait_ready or ready(now):
                    started = now
                    emit({"event": "window_start", "last": values})
                elif now >= wait_until:
                    emit({"event": "ready_timeout", "last": values})
                    return 2
            elif now - started >= options.seconds:
                emit({"event": "window_end", "elapsed_seconds": now - started})
                return 0
            if now >= next_summary:
                emit({"elapsed_seconds": now - started if started is not None else None,
                      "age_seconds": {t: round(now-last_seen[t], 2) if t in last_seen else None
                                      for t in topics}, "last": values})
                next_summary = now + 5
            rclpy.spin_once(node, timeout_sec=0.10)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
