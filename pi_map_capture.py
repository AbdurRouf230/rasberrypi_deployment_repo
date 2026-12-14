"""Area-map pictures on the Raspberry Pi drone (mission "area_map" from the PC).

The camera is simulated on the PC: its frames reach the Pi over Wi-Fi, a little late,
each stamped with the PC wall-clock time it was rendered. To know WHERE the drone was
when a frame was taken, the Pi keeps a short history of its PX4 poses and looks the
frame time up in it:

    frame time (PC clock) - clock offset PC->Pi  =  frame time on the Pi clock
    PX4 pose that arrived on the Pi at that time + half the link delay -> pose of the frame

The clock offset comes from small ping messages over the PC link (like NTP).

A picture is taken every `capture_interval` metres along a row (from the real height,
so any altitude keeps the overlap) and at both row ends, only while the drone is level.
Each picture is saved here (captures/<run>/drone<i+1>/map_*.jpg + map_images.jsonl) and
sent to the PC, which resends nothing but acks each one; unacked pictures are sent again.
"""

from __future__ import annotations

import base64
import bisect
import io
import json
import math
import threading
import time
from collections import deque
from pathlib import Path

REST_BASE_Z = 0.24      # base_link above the pad when PX4 z = 0 (same as the PC side)
CAMERA_UP = 0.10        # camera above base_link (x500_mono_cam_down)
MAX_TILT_DEG = 6.0
SETTLE_TIMEOUT_S = 6.0      # max wait for the level row-1 picture (taken BEFORE GO)
ROW_END_HOLD_S = 1.5        # hover exactly this long at each row end (same as the PC drones)
RESEND_S = 1.5
MAX_TRIES = 25


def tilt_deg(q) -> float:
    w, x, y, z = q
    return math.degrees(math.acos(max(-1.0, min(1.0, 1 - 2 * (x * x + y * y)))))


def quat_to_rpy(q):
    w, x, y, z = q
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))
    yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    return roll, pitch, yaw


class PoseHistory:
    """PX4 position + attitude by arrival time on the Pi (last ~15 s)."""

    def __init__(self, keep_s: float = 15.0):
        self.keep_s = keep_s
        self._lock = threading.Lock()
        self._pos: deque = deque()      # (t, n, e, d)
        self._att: deque = deque()      # (t, q)

    def add_pos(self, t, n, e, d):
        with self._lock:
            self._pos.append((t, float(n), float(e), float(d)))
            while self._pos and t - self._pos[0][0] > self.keep_s:
                self._pos.popleft()

    def add_q(self, t, q):
        with self._lock:
            self._att.append((t, [float(v) for v in q]))
            while self._att and t - self._att[0][0] > self.keep_s:
                self._att.popleft()

    @staticmethod
    def _interp(seq, t, fields):
        times = [s[0] for s in seq]
        k = bisect.bisect_left(times, t)
        if k <= 0:
            return seq[0] if seq and seq[0][0] - t < 0.05 else None
        if k >= len(seq):
            return seq[-1] if t - seq[-1][0] < 0.3 else None
        a, b = seq[k - 1], seq[k]
        f = (t - a[0]) / max(1e-6, b[0] - a[0])
        return (t,) + tuple(a[i] + (b[i] - a[i]) * f for i in fields)

    def at(self, t):
        """-> (n, e, d, q) at Pi time t, or None if t is outside the history."""
        with self._lock:
            pos = list(self._pos)
            att = list(self._att)
        if not pos or not att:
            return None
        p = self._interp(pos, t, (1, 2, 3))
        if p is None:
            return None
        times = [s[0] for s in att]
        k = bisect.bisect_left(times, t)
        near = [j for j in (k - 1, k) if 0 <= j < len(att)]
        j = min(near, key=lambda j: abs(times[j] - t))       # nearest attitude sample
        return p[1], p[2], p[3], att[j][1]


class ClockSync:
    """Offset PC clock - Pi clock from ping replies (best = smallest round trip)."""

    def __init__(self):
        self._samples: deque = deque(maxlen=40)
        self.warned = False

    def ping_payload(self) -> dict:
        return {"t1": time.time()}

    def on_reply(self, data: dict):
        try:
            t1, t2 = float(data["t1"]), float(data["t2"])
        except (KeyError, TypeError, ValueError):
            return
        t3 = time.time()
        rtt = t3 - t1
        if 0 <= rtt < 2.0:
            self._samples.append((rtt, t2 - (t1 + t3) / 2))

    def best(self):
        """-> (offset PC-Pi in s, one-way link delay in s) or (0, 0) without samples."""
        if not self._samples:
            return 0.0, 0.0
        rtt, off = min(self._samples)
        return off, rtt / 2


class ShotSender:
    """Sends map pictures to the PC until each one is acked."""

    def __init__(self, send):
        self._send = send
        self._lock = threading.Lock()
        self._pending: dict[int, list] = {}      # seq -> [payload, tries, last_sent]
        self.acked = 0
        self.failed = 0
        threading.Thread(target=self._loop, name="map_shot_sender", daemon=True).start()

    def send(self, seq: int, payload: dict):
        with self._lock:
            self._pending[seq] = [payload, 1, time.time()]
        self._send("mapshot", payload)

    def ack(self, data: dict):
        with self._lock:
            if self._pending.pop(data.get("seq"), None) is not None:
                self.acked += 1

    def pending(self) -> int:
        with self._lock:
            return len(self._pending)

    def _loop(self):
        while True:
            time.sleep(0.3)
            now = time.time()
            with self._lock:
                due = [(seq, item) for seq, item in self._pending.items() if now - item[2] >= RESEND_S]
            for seq, item in due[:4]:       # a few per round: do not flood the Wi-Fi
                if item[1] >= MAX_TRIES:
                    with self._lock:
                        if self._pending.pop(seq, None) is not None:
                            self.failed += 1
                    continue
                item[1] += 1
                item[2] = time.time()
                self._send("mapshot", item[0])


class MapCapture:
    def __init__(self, link, ctrl, capture_dir: Path, plan: dict, log):
        self.link, self.ctrl, self.log = link, ctrl, log
        self.dir = capture_dir
        self.meta = capture_dir.parent / "map_images.jsonl"
        self.plan = plan
        self.map = plan.get("map") or {}
        self.cam = self.map.get("camera") or {"hfov": 1.74, "width": 640, "height": 480}
        self.front_overlap = float(self.map.get("front_overlap", 0.7))
        self.fields_top = float(self.map.get("fields_top_m", 0.0))
        self.pad_top = float(plan.get("pad_top", 0.0))
        self.n = 0
        self.tilt_skips = 0
        self.no_pose = 0
        self.lags: list = []
        self._seen = -1
        self._row = None
        self.sender = ShotSender(link._udp_send)

    # ── geometry ─────────────────────────────────────────────────────────
    def cam_z(self, d: float) -> float:
        return self.pad_top + REST_BASE_Z + CAMERA_UP - d

    def interval(self, d: float) -> float:
        h = max(1.0, self.cam_z(d) - self.fields_top)
        along = 2 * h * math.tan(float(self.cam["hfov"]) / 2)
        return max(1.0, along * (1.0 - self.front_overlap))

    # ── frames ───────────────────────────────────────────────────────────
    def _new_frame(self):
        jpeg, count, stamp, arrived = self.link.latest_frame_stamped()
        if jpeg is None or count == self._seen:
            return None
        self._seen = count
        offset, delay = self.link.clock.best()
        if stamp is None:
            t = arrived                       # old PC code: no render time, use arrival
        else:
            t = stamp - offset                # render time on the Pi clock
        pose = self.link.poses.at(t + delay)  # PX4 data reaches the Pi `delay` later
        if pose is None:
            self.no_pose += 1
            return None
        self.lags.append(arrived - t)
        return jpeg, t, pose

    def begin_row(self, start, end, row_no: int):
        sx, sy = start
        dx, dy = end[0] - sx, end[1] - sy
        dist = math.hypot(dx, dy)
        u = (dx / dist, dy / dist) if dist > 0.01 else (0.0, 0.0)
        self._row = {"s": (sx, sy), "u": u, "dist": dist, "row": row_no, "next": None, "count": self.n}

    def tick(self):
        """Call often while flying a row: takes a picture when the next spot is passed."""
        row = self._row
        if row is None:
            return
        got = self._new_frame()
        if got is None:
            return
        jpeg, t, (n, e, d, q) = got
        along = (n - row["s"][0]) * row["u"][0] + (e - row["s"][1]) * row["u"][1]
        if row["next"] is None:
            row["next"] = 0.0                                   # first picture right at the row start
        if row["next"] <= along < row["dist"] - 1.0:
            if self._shoot(jpeg, t, n, e, d, q, row["row"], "row"):
                row["next"] = along + self.interval(d) * 0.9    # frames come ~4x/s: stay inside the overlap

    def end_row(self) -> int:
        count = self.n - (self._row or {}).get("count", self.n)
        self._row = None
        return count

    def settle_shoot(self, point, row_no: int, kind: str, spin, aborted, hold_s=None) -> bool:
        """Hover over `point` and take one level picture.

        hold_s=None: until level (max SETTLE_TIMEOUT_S), used before GO.
        hold_s=N: hover EXACTLY N seconds (row ends), same as the PC drones, so all
        drones keep the same pace however late the Wi-Fi frames are.
        """
        self.ctrl._hold_x, self.ctrl._hold_y = point
        end = time.time() + (hold_s if hold_s is not None else SETTLE_TIMEOUT_S)
        best = None
        shot = False
        while time.time() < end and not aborted():
            spin()
            got = None if shot else self._new_frame()
            if got is None:
                continue
            jpeg, t, (n, e, d, q) = got
            near = math.hypot(n - point[0], e - point[1]) < 1.0
            if near and (best is None or tilt_deg(q) < tilt_deg(best[2][3])):
                best = got
            if near and tilt_deg(q) < MAX_TILT_DEG / 2:
                shot = self._shoot(jpeg, t, n, e, d, q, row_no, kind)
                if shot and hold_s is None:
                    return True
        if not shot and best is not None:
            jpeg, t, (n, e, d, q) = best
            shot = self._shoot(jpeg, t, n, e, d, q, row_no, kind)
        return shot

    def _shoot(self, jpeg, t, n, e, d, q, row_no, kind) -> bool:
        tilt = tilt_deg(q)
        if tilt > MAX_TILT_DEG:
            self.tilt_skips += 1
            return False
        width, height = int(self.cam.get("width", 640)), int(self.cam.get("height", 480))
        try:
            from PIL import Image
            width, height = Image.open(io.BytesIO(jpeg)).size
        except Exception:
            pass
        world = self.link.world_xy(n, e)
        if world is None:
            return False
        fx = (width / 2) / math.tan(float(self.cam["hfov"]) / 2)
        roll, pitch, yaw = quat_to_rpy(q)
        self.n += 1
        name = f"map_r{row_no:02d}_{self.n:04d}.jpg"
        record = {
            "drone": self.link.index + 1, "row": row_no, "kind": kind, "seq": self.n, "t": round(t, 3),
            "x": round(world[0], 3), "y": round(world[1], 3), "cam_z": round(self.cam_z(d), 3),
            "height_above_ground": round(self.cam_z(d) - self.fields_top, 3),
            "ned": [round(n, 3), round(e, 3), round(d, 3)], "q": [round(v, 6) for v in q],
            "roll_deg": round(math.degrees(roll), 2), "pitch_deg": round(math.degrees(pitch), 2),
            "yaw_deg": round(math.degrees(yaw), 2), "tilt_deg": round(tilt, 2),
            "width": width, "height": height, "fx": round(fx, 3), "fy": round(fx, 3),
            "cx": width / 2, "cy": height / 2, "source": "raspberry_pi",
        }
        try:
            (self.dir / name).write_bytes(jpeg)
            rec = dict(record, file=f"{self.dir.name}/{name}")
            with open(self.meta, "a", encoding="utf-8") as f:
                f.write(json.dumps(rec) + "\n")
        except OSError as exc:
            self.log(f"⚠️  map picture save failed: {exc}")
        self.sender.send(self.n, {"record": dict(record, name=name),
                                  "jpeg": base64.b64encode(jpeg).decode("ascii")})
        return True

    def summary(self) -> str:
        lag = sorted(self.lags)[len(self.lags) // 2] if self.lags else 0.0
        offset, delay = self.link.clock.best()
        return (f"{self.n} map pictures ({self.sender.acked} received by the PC, {self.sender.pending()} "
                f"still sending, {self.sender.failed} lost), frames {lag * 1000:.0f} ms late "
                f"(matched to the pose at render time), clock offset PC-Pi {offset * 1000:+.0f} ms, "
                f"link delay {delay * 1000:.0f} ms, {self.tilt_skips} skipped (not level)")
