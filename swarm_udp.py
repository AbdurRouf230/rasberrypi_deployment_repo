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

Every message is cut into datagrams of at most CHUNK bytes. Bigger UDP packets
get split by IP (fragments), and the Windows NAT used by WSL drops fragments:
then small messages (status) arrive but the plan and camera frames never do.

Datagram: b"SWK" + header(msg id, chunk index, chunk count) + part of the body
Body:     b"J" + JSON {"t": kind, "d": data}   kind: assignment command box state hello
                                                 tsync (clock offset) mapshot / mapshot_ack
          b"I" + drone index (1 byte) + JPEG    camera frame (old, no time stamp)
          b"T" + drone index (1 byte) + render time (float64, PC wall clock) + JPEG
"""

from __future__ import annotations

import itertools
import json
import random
import socket
import struct
import time
from typing import Optional

DEFAULT_PORT = 8990
CHUNK = 1200                       # bytes per datagram: below any Wi-Fi / VPN MTU, never fragmented
_HDR = struct.Struct("!IHH")       # message id, chunk index, chunk count
_MAGIC = b"SWK"
_ids = itertools.count(random.randrange(1 << 30))


def make_socket(bind_port: int = 0) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 21)
    sock.bind(("0.0.0.0", int(bind_port)))
    sock.settimeout(0.2)
    return sock


def _chunks(body: bytes) -> list[bytes]:
    msg_id = next(_ids) & 0xFFFFFFFF
    parts = [body[i:i + CHUNK] for i in range(0, len(body), CHUNK)] or [b""]
    return [_MAGIC + _HDR.pack(msg_id, n, len(parts)) + part for n, part in enumerate(parts)]


def pack_json(kind: str, data: dict) -> list[bytes]:
    """-> list of datagrams (send them all)."""
    return _chunks(b"J" + json.dumps({"t": kind, "d": data}, separators=(",", ":")).encode("utf-8"))


_STAMP = struct.Struct("!d")


def pack_image(index: int, frame_id: int, jpeg: bytes, stamp: float | None = None) -> list[bytes]:
    """-> list of datagrams. stamp = PC wall-clock time the frame was rendered (frame_id unused)."""
    if stamp is None:
        return _chunks(b"I" + bytes([index & 0xFF]) + jpeg)
    return _chunks(b"T" + bytes([index & 0xFF]) + _STAMP.pack(float(stamp)) + jpeg)


def send_all(sock: socket.socket, packets: list[bytes], addr) -> int:
    sent = 0
    for packet in packets:
        try:
            sock.sendto(packet, addr)
            sent += 1
        except OSError:
            break
    return sent


class Assembler:
    """Puts chunks back together. Incomplete messages are dropped after 3 s."""

    def __init__(self):
        self._parts: dict[tuple, tuple[int, dict[int, bytes], float]] = {}

    def add(self, packet: bytes, source=None) -> Optional[bytes]:
        if len(packet) < len(_MAGIC) + _HDR.size or not packet.startswith(_MAGIC):
            return None
        msg_id, n, count = _HDR.unpack_from(packet, len(_MAGIC))
        body = packet[len(_MAGIC) + _HDR.size:]
        if count <= 1:
            return body
        key = (source, msg_id)
        now = time.time()
        entry = self._parts.get(key)
        if entry is None:
            if len(self._parts) > 64:   # forget old incomplete messages
                for k in [k for k, v in self._parts.items() if now - v[2] > 3.0]:
                    del self._parts[k]
            entry = (count, {}, now)
            self._parts[key] = entry
        entry[1][n] = body
        if len(entry[1]) == entry[0]:
            del self._parts[key]
            return b"".join(entry[1][k] for k in range(entry[0]))
        return None


# old name, still accepted
ImageAssembler = Assembler


def is_old_version(packet: bytes) -> bool:
    """True for a datagram from the previous link version (one big datagram per message)."""
    return packet[:3] in (b"SWJ", b"SWI")


def parse(packet: bytes, assembler: Assembler, source=None):
    """-> ("json", kind, data) | ("image", index, jpeg, stamp|None) | None (incomplete or not ours)"""
    body = assembler.add(packet, source)
    if not body:
        return None
    if body[:1] == b"J":
        try:
            msg = json.loads(body[1:].decode("utf-8"))
        except (UnicodeDecodeError, ValueError):
            return None
        if isinstance(msg, dict) and isinstance(msg.get("d"), dict):
            return "json", str(msg.get("t", "")), msg["d"]
        return None
    if body[:1] == b"I" and len(body) >= 2:
        return "image", body[1], body[2:], None
    if body[:1] == b"T" and len(body) >= 2 + _STAMP.size:
        return "image", body[1], body[2 + _STAMP.size:], _STAMP.unpack_from(body, 2)[0]
    return None
