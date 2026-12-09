"""Direct UDP link between the PC and the Raspberry Pi (works with WSL NAT).

Keep this file IDENTICAL in:
    Remain_five_drone/swarm_udp.py   (PC / WSL)
    Rasberry_pi_code/swarm_udp.py    (Raspberry Pi)

Why: with WSL in NAT mode ROS 2 (DDS) cannot reach the Pi, so the Pi never
heard START, never got camera frames and its box alert never reached the PC.
This link carries exactly those messages over plain UDP. The PC always sends
first (like the PX4 XRCE relay), so the Pi's replies come back through the
Windows NAT without any firewall or WSL settings.

    PC  pi_link_bridge.py  --UDP 8990-->  Pi  pi_drone_node.py
        plan, start/rtb/land, box_found,      its state, box_found
        other drones' states, camera JPEG <--

Packets
    b"SWJ" + JSON {"t": kind, "d": data}      kind: assignment command box state hello
    b"SWI" + header + JPEG chunk              camera frame (split into chunks)
"""

from __future__ import annotations

import json
import socket
import struct
import time
from typing import Optional

DEFAULT_PORT = 8990
CHUNK = 16000                      # bytes of JPEG per datagram
_IMG_HDR = struct.Struct("!BIHH")  # drone index, frame id, chunk index, chunk count


def make_socket(bind_port: int = 0) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 21)
    sock.bind(("0.0.0.0", int(bind_port)))
    sock.settimeout(0.2)
    return sock


def pack_json(kind: str, data: dict) -> bytes:
    return b"SWJ" + json.dumps({"t": kind, "d": data}, separators=(",", ":")).encode("utf-8")


def pack_image(index: int, frame_id: int, jpeg: bytes) -> list[bytes]:
    parts = [jpeg[i:i + CHUNK] for i in range(0, len(jpeg), CHUNK)] or [b""]
    fid = frame_id & 0xFFFFFFFF
    return [b"SWI" + _IMG_HDR.pack(index & 0xFF, fid, n, len(parts)) + part for n, part in enumerate(parts)]


class ImageAssembler:
    """Rebuilds JPEG frames from chunks; keeps only the newest frame per drone."""

    def __init__(self):
        self._parts: dict[int, tuple[int, int, dict[int, bytes], float]] = {}

    def add(self, packet: bytes) -> Optional[tuple[int, bytes]]:
        if len(packet) < 3 + _IMG_HDR.size:
            return None
        index, fid, n, count = _IMG_HDR.unpack_from(packet, 3)
        body = packet[3 + _IMG_HDR.size:]
        cur = self._parts.get(index)
        if cur is None or cur[0] != fid:
            if cur is not None and fid < cur[0] and time.time() - cur[3] < 2.0:
                return None  # late chunk of an older frame
            cur = (fid, count, {}, time.time())
            self._parts[index] = cur
        cur[2][n] = body
        if len(cur[2]) == cur[1]:
            del self._parts[index]
            return index, b"".join(cur[2][k] for k in range(cur[1]))
        return None


def parse(packet: bytes, images: ImageAssembler):
    """-> ("json", kind, data) | ("image", index, jpeg) | None"""
    if packet.startswith(b"SWJ"):
        try:
            msg = json.loads(packet[3:].decode("utf-8"))
        except (UnicodeDecodeError, ValueError):
            return None
        if isinstance(msg, dict) and isinstance(msg.get("d"), dict):
            return "json", str(msg.get("t", "")), msg["d"]
        return None
    if packet.startswith(b"SWI"):
        done = images.add(packet)
        if done:
            return "image", done[0], done[1]
    return None
