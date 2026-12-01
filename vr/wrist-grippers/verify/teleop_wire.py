"""Summarize the Modbus transactions visible on Luna's Orin Ethernet port."""

from bisect import bisect_left
from collections import Counter
from ipaddress import IPv4Address
import struct


def crc(data):
    value = 0xffff
    for octet in data:
        value ^= octet
        for _ in range(8):
            value = (value >> 1) ^ (0xa001 if value & 1 else 0)
    return value


def packets(path, orin_ip="6.6.7.100", controller_ip="6.6.7.190"):
    orin, controller = (IPv4Address(ip).packed for ip in (orin_ip, controller_ip))
    with path.open("rb") as stream:
        header = stream.read(24)
        if len(header) != 24 or header[:4] != b"\xd4\xc3\xb2\xa1" or struct.unpack_from("<I", header, 20)[0] != 1:
            raise ValueError("Expected a little-endian Ethernet pcap from tcpdump")
        while meta := stream.read(16):
            seconds, micros, size, original = struct.unpack("<IIII", meta)
            frame = stream.read(size)
            if len(frame) != size or size != original:
                raise ValueError("Truncated Ethernet capture")
            if len(frame) < 42 or frame[12:14] != b"\x08\x00" or frame[23] != 17:
                continue
            udp = 14 + 4 * (frame[14] & 15)
            sport, dport, length = struct.unpack_from("!HHH", frame, udp)
            body = frame[udp + 8:udp + length]
            if len(body) < 16:
                continue
            _, channel, _, count = struct.unpack_from("<4I", body)
            if channel != 2 or not 0 < count <= min(64, len(body) - 16):
                continue
            source = frame[26:30]
            destination = frame[30:34]
            request = (source, destination) == (orin, controller)
            if not request and (source, destination) != (controller, orin):
                continue
            port = dport if request or dport in (3723, 3724) else sport
            if port in (3723, 3724):
                yield seconds + micros / 1_000_000, port - 3723, request, body[16:16 + count]


def outcome(request, reply):
    expected = 5 + 2 * int.from_bytes(request[4:6], "big") if request[1] == 3 else 8
    if not reply:
        return "empty"
    if len(reply) == 5 and reply[:2] == bytes((request[0], request[1] | 128)) and not crc(reply):
        return "exception"
    if len(reply) != expected:
        return "short" if len(reply) < expected else "long"
    if crc(reply):
        return "crc"
    if request[1] == 3:
        return "ok" if reply[:3] == bytes((request[0], 3, expected - 5)) else "mismatch"
    return "ok" if reply[:6] == request[:6] else "mismatch"


def summarize(path, start, end, orin_ip="6.6.7.100", controller_ip="6.6.7.190"):
    send = ([], [])
    receive = ([], [])
    for at, side, outbound, body in packets(path, orin_ip, controller_ip):
        (send if outbound else receive)[side].append((at, body))
    result = {}
    for side, label in enumerate(("L", "R")):
        counts = {name: Counter() for name in ("read", "write_target", "start", "stop")}
        bad_reads = Counter()
        times = [at for at, _ in receive[side]]
        for index, (at, request) in enumerate(send[side]):
            if not start <= at < end or len(request) < 8 or request[1] not in (3, 6, 16) or crc(request):
                continue
            limit = at + .9
            if index + 1 < len(send[side]):
                limit = min(limit, send[side][index + 1][0])
            first = bisect_left(times, at)
            last = bisect_left(times, limit)
            reply = b"".join(body for _, body in receive[side][first:last])
            kind = {3: "read", 16: "write_target"}.get(request[1])
            if kind is None:
                kind = "start" if request[4:6] == b"\x00\x01" else "stop"
            status = outcome(request, reply)
            counts[kind][status] += 1
            if kind == "read" and status != "ok":
                bad_reads[f"0x{request[2:4].hex()} {status}"] += 1
        result[label] = {"counts": {key: dict(values) for key, values in counts.items()},
                         "read_errors_by_register": dict(bad_reads)}
    return result
