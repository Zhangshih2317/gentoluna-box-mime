"""Guide and record a supervised, firmware-to-firmware PICO gripper comparison."""

import argparse
from datetime import datetime
from getpass import getpass
from ipaddress import IPv4Address
import json
import math
from pathlib import Path
import re
import shlex
import sys
from threading import Event, Thread
import time

from teleop_metrics import PAIRED_SECONDS, analyze, scenario, timestamp
from teleop_wire import summarize


ROOT = Path(__file__).resolve().parents[2]
BASELINE = ROOT / "records" / "wrist485-20261201" / "20261130-pico-baseline"
OBSERVER = Path(__file__).with_name("watch_retry.py")
UNITS = "apex-robot apex-teleop apex-tool"
JOURNAL = "journalctl --no-pager -o short-iso-precise -u apex-robot -u apex-teleop -u apex-tool"
SIDE_NAME = {"L": "左", "R": "右"}
SDK_FILE = "/usr/local/lib/luna-apex-wrist/sdk/libGentoSDK.so"
NODE_FILE = "/opt/kernelmind/apex/install/marvin_ros_control/lib/marvin_ros_control/marvin_robot_node"
CONFIG_FILE = "/opt/kernelmind/apex/install/marvin_ros_control/share/marvin_ros_control/config/robot_param_luna.yaml"


def group_cues(rows, key, max_gap):
    index = 0
    while index < len(rows):
        first = rows[index]
        group = [first]
        if index + 1 < len(rows):
            other = rows[index + 1]
            if (other["side"] != first["side"] and other[key] == first[key]
                    and other["at_s"] - first["at_s"] <= max_gap):
                group.append(other)
        yield first, sorted(group, key=lambda item: item["side"])
        index += len(group)


def cues(reference):
    result = [(0, "保持双腕在现场确认的位置。准备按提示操作。")]
    enables = [dict(event, at_s=round(event["time"] - reference["start"], 3))
               for event in reference["enables"]]
    for first, group in group_cues(enables, "enabled", .15):
        label = "、".join(SIDE_NAME[item["side"]] for item in group)
        text = "握住侧握键，先松扳机" if first["enabled"] else "释放侧握键"
        result.append((first["at_s"], f"{label} {text}"))
    for first, group in group_cues(scenario(reference), "target", PAIRED_SECONDS):
        label = "、".join(SIDE_NAME[item["side"]] + ("夹物" if item["loaded_hold"] else "")
                         for item in group)
        result.append((first["at_s"], label + (" 按扳机闭合" if first["target"] else " 松扳机张开")))
    return sorted(result)


def metadata(folder):
    path = folder / "session.json"
    return json.loads(path.read_text(encoding="utf-8")) if path.is_file() else {}


def hashes(text):
    return {file: digest for digest, file in re.findall(r"^([a-f0-9]{64})  (/\S+)$", text, re.M)}


def recorded_software(baseline):
    recorded = hashes(metadata(baseline).get("before", ""))
    return {key: recorded[key] for key in (SDK_FILE, NODE_FILE) if key in recorded}


def comparison(reference, after):
    before, fresh = reference["metrics"], after["metrics"]
    checks = []
    for key, label, lower, upper in (
        ("duration_s", "观测时长", .90, 1.10),
        ("observed_edges", "手柄边沿数量", .80, 1.20),
        ("near_simultaneous_pairs", "近同时双手开合", .70, 1.30),
        ("quick_reversals", "快速反向", .60, 1.40),
        ("loaded_holds_confirmed", "确认的持物停稳", .70, 1.30),
    ):
        old, new = before[key], fresh[key]
        if old and not lower * old <= new <= upper * old:
            checks.append(f"{label}差异较大 ({old} → {new})")
    for side in SIDE_NAME:
        old, new = before["side_enabled_s"][side], fresh["side_enabled_s"][side]
        if old and not .80 * old <= new <= 1.20 * old:
            checks.append(f"{SIDE_NAME[side]}侧有效操作时长差异较大 ({old} → {new} 秒)")
        old, new = before["edges_by_side"][side], fresh["edges_by_side"][side]
        if old and not .80 * old <= new <= 1.20 * old:
            checks.append(f"{SIDE_NAME[side]}侧扳机边沿数量差异较大 ({old} → {new})")

    if checks:
        verdict = "场景可比性不足，保留测量值"
    else:
        metrics = ("status_empty_suspensions_per_min", "status_empty_suspension_side_s")
        if all(fresh[key] < before[key] for key in metrics):
            if (fresh["confirmed_motions_per_edge_percent"] < before["confirmed_motions_per_edge_percent"]
                    or fresh["suspensions_open_at_end"] > before["suspensions_open_at_end"]):
                verdict = "暂停减少，动作确认或恢复结果仍需核对"
            else:
                verdict = "本次复测的状态读空暂停减少"
        elif all(fresh[key] >= before[key] for key in metrics):
            verdict = "本次复测未观察到状态读空暂停改善"
        else:
            verdict = "本次复测的暂停次数和累计时长变化方向不同"
    return {"verdict": verdict, "scenario_differences": checks, "baseline": before, "current": fresh}


def render_comparison(result):
    left, right = result["baseline"], result["current"]
    rows = [
        ("观测时长 (秒)", "duration_s"),
        ("观察到的扳机边沿", "observed_edges"),
        ("Apex 接受的扳机请求", "apex_requests"),
        ("状态读空引起的暂停次数", "status_empty_suspensions"),
        ("状态读空暂停 / 分钟", "status_empty_suspensions_per_min"),
        ("状态读空暂停累计侧秒", "status_empty_suspension_side_s"),
        ("最长单侧状态读空暂停 (秒)", "longest_status_empty_suspend_s"),
        ("PICO 在线且至少一侧侧握有效时的状态读空暂停", "status_empty_with_grip"),
        ("这些暂停的累计侧秒", "status_empty_with_grip_side_s"),
        ("没有对应启动的 Apex 请求", "apex_requests_without_start"),
        ("缺失启动回执", "start_ack_missing"),
        ("启动记录总数", "starts"),
        ("实体动作确认数", "confirmed_motions"),
        ("实体动作确认 / 所见扳机边沿 (%)", "confirmed_motions_per_edge_percent"),
        ("结束时仍未恢复的暂停", "suspensions_open_at_end"),
        ("确认的持物停稳", "loaded_holds_confirmed"),
        ("PICO 心跳超时", "pico_heartbeat_timeouts"),
    ]
    lines = [result["verdict"], "", "| 指标 | 历史 | 复测 |", "| --- | ---: | ---: |"]
    for label, key in rows:
        values = [item[key] if item[key] is not None else "—" for item in (left, right)]
        lines.append(f"| {label} | {values[0]} | {values[1]} |")
    lines.append("| 暂停中未进入 Apex 的扳机边沿 | "
                 f"{left['edges_without_apex_request'].get('during_suspend', 0)} | "
                 f"{right['edges_without_apex_request'].get('during_suspend', 0)} |")
    for label, key in (("请求到首次动作确认中位数", "median_s"), ("请求到首次动作确认 P95", "p95_s")):
        values = [item["motion_confirmation_latency"][key] for item in (left, right)]
        lines.append(f"| {label} (秒) | {values[0] if values[0] is not None else '—'} "
                     f"| {values[1] if values[1] is not None else '—'} |")
    if result["scenario_differences"]:
        lines.extend(("", *(f"- {item}" for item in result["scenario_differences"])))
    capture = result.get("current_wire")
    if capture:
        lines.extend(("", "本轮 Orin 网口记录"))
        for side, entry in capture.items():
            lines.append(f"- {SIDE_NAME[side]}侧 `{json.dumps(entry['counts'], ensure_ascii=False)}`")
    if result.get("capture_warning"):
        lines.extend(("", result["capture_warning"]))
    if result.get("software_match"):
        lines.extend(("", "与基线的文件哈希核对"))
        lines.extend(f"- {Path(path).name} {status}" for path, status in result["software_match"].items())
    lines.extend(("", "历史未采集 485 报文。网口统计用于本轮定位，"
                  "两轮的效果比较使用共同的 ROS 话题和 Apex 日志。单次现场对照无法独立归因到固件。"))
    return "\n".join(lines) + "\n"


def run_remote(client, command, timeout=12):
    _, stdout, stderr = client.exec_command(command, timeout=timeout)
    output = stdout.read()
    error = stderr.read().decode("utf-8", "replace").strip()
    status = stdout.channel.recv_exit_status()
    if status:
        raise RuntimeError(error or f"Orin command exited with status {status}")
    return output.decode("utf-8", "replace")


def sudo(client, command, timeout, password):
    stdin, stdout, stderr = client.exec_command(
        "sudo -S -p '' /bin/bash -c " + shlex.quote(command), timeout=timeout)
    stdin.write(password + "\n")
    stdin.flush()
    stdin.channel.shutdown_write()
    return stdout, stderr


class Capture:
    def __init__(self, client, file, seconds, password, packet_filter):
        self.client = client
        self.password = password
        self.error = None
        self.ready = Event()
        command = (f'printf "PID %s\\n" "$$" >&2; exec /usr/bin/timeout --signal=INT '
                   f'--kill-after=3s {seconds}s /usr/bin/tcpdump -p -i eth0 -nn -U -s 1500 -w - '
                   + shlex.quote(packet_filter))
        self.stdout, self.stderr = sudo(client, command, seconds + 8, self.password)
        pid = self.stderr.readline().strip()
        if not re.fullmatch(r"PID [1-9]\d*", pid):
            raise RuntimeError("Could not start Ethernet capture")
        self.pid = int(pid.split()[1])
        self.reader = Thread(target=self.collect, args=(file,), daemon=True)
        self.reader.start()
        if not self.ready.wait(6) or self.error:
            self.stop()
            raise RuntimeError(f"Ethernet capture unavailable: {self.error}")

    def collect(self, path):
        try:
            with path.open("wb") as file, self.stdout:
                header = self.stdout.read(24)
                if len(header) != 24 or header[:4] != b"\xd4\xc3\xb2\xa1":
                    raise RuntimeError("Missing tcpdump pcap header")
                file.write(header)
                self.ready.set()
                while chunk := self.stdout.read(32768):
                    file.write(chunk)
        except Exception as error:
            self.error = error
        finally:
            self.ready.set()

    def stop(self):
        pid = self.pid
        command = (f'if [ "$(readlink /proc/{pid}/exe)" = /usr/bin/timeout ] && '
                   f'tr "\\0" " " < /proc/{pid}/cmdline | grep -Fq "/usr/bin/tcpdump -p -i eth0"; '
                   f'then kill -INT {pid}; fi')
        stdout, stderr = sudo(self.client, command, 8, self.password)
        stdout.read()
        if stdout.channel.recv_exit_status():
            raise RuntimeError(stderr.read().decode("utf-8", "replace"))
        self.reader.join(8)
        if self.reader.is_alive() or self.error:
            raise RuntimeError(f"Packet capture incomplete: {self.error}")
        return self.stderr.read().decode("utf-8", "replace").strip()


def observe(client, folder, seconds, wait_ready, schedule):
    command = ("source /etc/apex/apex_ros_env.sh && exec /usr/bin/timeout --kill-after=3s "
               f"{math.ceil(seconds + wait_ready + 8)}s python3 -B -u -c "
               f"{shlex.quote(OBSERVER.read_text(encoding='utf-8'))} "
               f"--seconds {seconds} --wait-ready {wait_ready}")
    result = {"start": None, "end": None, "status": None}
    with client.get_transport().open_session(timeout=5) as channel:
        channel.settimeout(9)
        channel.exec_command(command)
        started = Event()
        finished = Event()
        error = []

        def receive():
            try:
                with channel.makefile("rb") as source, (folder / "topics.jsonl").open("w", encoding="utf-8") as file:
                    for data in source:
                        raw = data.decode("utf-8", "replace")
                        row = json.loads(raw)
                        file.write(raw)
                        file.flush()
                        if row.get("event") == "window_start":
                            result["start"] = timestamp(row["time"])
                            result["local_start"] = time.monotonic()
                            started.set()
                        elif row.get("event") == "window_end":
                            result["end"] = timestamp(row["time"])
                result["status"] = channel.recv_exit_status()
                (folder / "observer.stderr").write_text(
                    channel.makefile_stderr("rb").read().decode("utf-8", "replace"), encoding="utf-8")
            except Exception as exc:
                error.append(exc)
            finally:
                started.set()
                finished.set()

        thread = Thread(target=receive, daemon=True)
        thread.start()
        try:
            if not started.wait(wait_ready + 10):
                raise RuntimeError("Orin did not start its observation window")
            if result["start"] is not None:
                print(f"开始采集，时长 {seconds:.1f} 秒。", flush=True)
                for at, cue in schedule:
                    delay = result["local_start"] + at - time.monotonic()
                    if finished.wait(max(0, delay)):
                        break
                    print(f"{at:06.2f}s  {cue}", flush=True)
            if not finished.wait(seconds + 12):
                raise RuntimeError("Orin observation did not finish")
            if error:
                raise RuntimeError(f"Observer failed: {error[0]}")
            if result["status"] or result["end"] is None:
                raise RuntimeError("采集未完成。待真实 PICO 连线、双臂阻抗、两爪张开并松开侧握后开始。")
        finally:
            if not finished.is_set():
                channel.close()
                thread.join(2)
    return result["start"], result["end"]


def capture(args, reference):
    sys.path.insert(0, str(ROOT))
    from control_grippers import connect

    quick = args.command == "smoke"
    seconds = args.seconds if quick else reference["metrics"]["duration_s"]
    wait_ready = 0 if quick else args.wait_ready
    folder = args.output
    with connect() as client:
        client.get_transport().set_keepalive(5)
        identity = run_remote(client, f"systemctl show -p Id -p ActiveState -p MainPID {UNITS}\n"
                              f"sha256sum {SDK_FILE} {NODE_FILE} {CONFIG_FILE}")
        if not quick and re.findall(r"^ActiveState=(.+)$", identity, re.M) != ["active"] * 3:
            raise RuntimeError("请从 Apex 启动 Robot、Tool、Teleop 后再运行正式采集。")
        password = getpass("Orin sudo 密码（已配置免密时直接回车） ")
        folder.mkdir(parents=True, exist_ok=False)
        print(f"采集目录 {folder.resolve()}", flush=True)
        packet_filter = f"host {args.orin_ip} and host {args.controller_ip} and udp and (port 3723 or port 3724)"
        capture = Capture(client, folder / "eth0.pcap", math.ceil(seconds + wait_ready + 20),
                          password, packet_filter)
        try:
            if not quick:
                print("等待 PICO 连线、双臂阻抗、双爪张开和侧握松开。", flush=True)
            start, end = observe(client, folder, seconds, wait_ready, [] if quick else cues(reference))
            time.sleep(1)
        finally:
            (folder / "capture.log").write_text(capture.stop() + "\n", encoding="utf-8")
        logs = run_remote(client, f"{JOURNAL} --since @{math.floor(start)} --until @{math.ceil(end)}")
        after = run_remote(client, f"systemctl show -p Id -p ActiveState -p MainPID {UNITS}")
    (folder / "apex.log").write_text(logs, encoding="utf-8")
    (folder / "session.json").write_text(json.dumps({
        "mode": args.command, "firmware_operator_reported": args.firmware,
        "fixture_operator_reported": args.fixture, "before": identity, "after": after,
        "orin_ip": str(args.orin_ip), "controller_ip": str(args.controller_ip),
    }, ensure_ascii=False, indent=2), encoding="utf-8")
    return folder


def compare(reference, directory, known_software, pico_online=False):
    current = analyze(directory, pico_online=pico_online)
    result = comparison(reference, current)
    result["current_session"] = meta = metadata(directory)
    if meta.get("mode") == "smoke":
        result["scenario_differences"].append("此目录是采集链路检查")
        result["verdict"] = "仅验证采集链路"
    before = re.findall(r"^MainPID=(\d+)$", meta.get("before", ""), re.M)
    after = re.findall(r"^MainPID=(\d+)$", meta.get("after", ""), re.M)
    if before != after:
        result["scenario_differences"].append("采集中 Apex 进程变更")
        result["verdict"] = "场景可比性不足，保留测量值"
    current_hashes = hashes(meta.get("before", ""))
    result["software_match"] = {}
    for path, expected in known_software.items():
        current_digest = current_hashes.get(path)
        if current_digest is None:
            result["software_match"][path] = "本轮缺少读回"
        elif current_digest == expected:
            result["software_match"][path] = "一致"
        else:
            result["software_match"][path] = "有变更"
            result["scenario_differences"].append(f"{Path(path).name} 与历史基线不同")
            result["verdict"] = "场景可比性不足，保留测量值"
    pcap = directory / "eth0.pcap"
    wire_summary = directory / "wire-summary.json"
    if pcap.is_file():
        result["current_wire"] = summarize(
            pcap, current["start"], current["end"],
            meta.get("orin_ip", "6.6.7.100"), meta.get("controller_ip", "6.6.7.190"))
    elif wire_summary.is_file():
        scope = "pico_online" if pico_online else "observation"
        result["current_wire"] = json.loads(wire_summary.read_text(encoding="utf-8"))[scope]
    capture_log = directory / "capture.log"
    if "current_wire" in result and capture_log.is_file():
        text = capture_log.read_text(encoding="utf-8")
        result["capture_statistics"] = text
        dropped = re.search(r"(\d+) packets dropped by kernel", text)
        if not dropped or int(dropped[1]):
            result["capture_warning"] = "网口采集完整性待核对，报文超时统计只作线索。"
    result["unpaired_or_superseded_requests"] = [
        row for row in current["requests"] if "start" not in row
    ]
    result["current_suspensions"] = current["suspensions"]
    return result


def main():
    sys.stdout.reconfigure(encoding="utf-8")
    sys.stderr.reconfigure(encoding="utf-8")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", type=Path, default=BASELINE)
    commands = parser.add_subparsers(dest="command", required=True)
    plan = commands.add_parser("plan")
    plan.add_argument("--output", type=Path, help="Write the schedule and baseline metrics as JSON")
    compare_parser = commands.add_parser("compare")
    compare_parser.add_argument("directory", type=Path)
    compare_parser.add_argument("--pico-online", action="store_true", help="Use the PICO online interval")
    compare_parser.add_argument("--output", type=Path, help="Write the comparison to a separate directory")
    for name in ("capture", "smoke"):
        cmd = commands.add_parser(name)
        cmd.add_argument("--output", type=Path, required=True)
        cmd.add_argument("--firmware", default="")
        cmd.add_argument("--fixture", default="")
        cmd.add_argument("--orin-ip", type=IPv4Address, default="6.6.7.100", help="Orin's controller-facing IPv4")
        cmd.add_argument("--controller-ip", type=IPv4Address, default="6.6.7.190")
        if name == "capture":
            cmd.add_argument("--wait-ready", type=int, default=120, choices=range(1, 301), metavar="SECONDS")
        else:
            cmd.add_argument("--seconds", type=int, default=8, choices=range(2, 61), metavar="SECONDS")
    args = parser.parse_args()
    offline = args.command == "compare"
    pico_online = offline and args.pico_online
    reference = analyze(args.baseline, pico_online=pico_online)
    if args.command == "plan":
        schedule = cues(reference)
        if args.output is not None:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(
                {"baseline": reference["metrics"], "operator_cues": schedule,
                 "trigger_edges": scenario(reference)}, ensure_ascii=False, indent=2), encoding="utf-8")
        for at, label in schedule:
            print(f"{at:06.2f}s  {label}")
        return 0
    try:
        directory = args.directory if offline else capture(args, reference)
        result = compare(reference, directory, recorded_software(args.baseline), pico_online)
        output = (args.output or directory) if offline else directory
        output.mkdir(parents=True, exist_ok=True)
        text = render_comparison(result)
        (output / "comparison.json").write_text(json.dumps(result, indent=2, ensure_ascii=False), encoding="utf-8")
        (output / "comparison.md").write_text(text, encoding="utf-8")
    except (RuntimeError, OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    print(text, end="")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
