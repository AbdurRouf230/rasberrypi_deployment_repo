#!/usr/bin/env python3
"""Raspberry Pi companion node: fly ONE drone of the 6-drone Gazebo swarm.

The Pi acts as the drone's companion computer. PX4 SITL instance <i> runs on
the PC and stands in for the Pixhawk; its uXRCE-DDS traffic is forwarded by
udp_relay.py on the PC to the MicroXRCEAgent running on this Pi:

    PX4 SITL <i> (PC) --UDP--> MicroXRCEAgent (Pi) --> /px4_<i>/fmu/...  <--> this node

The other five drones keep flying from the PC (Remain_five_drone/).

What this node does
  * waits for PX4 (/px4_<i>/fmu/out/...) and for its survey patch;
  * takes off in its slot, flies to the start of its patch and hovers there;
    when every drone is on its patch the PC sends GO ("survey") and all drones
    fly their lawn-mower rows together; then back to its spawn point and land
    (same offboard DroneController as the PC uses);
  * publishes /px4_<i>/swarm_state at 2 Hz and reads the other drones' states
    to keep clear of them;
  * runs YOLO on /px4_<i>/camera/image/compressed (sent by the PC camera relay)
    and publishes /swarm/box_found on a hit; any box_found recalls it to base;
    every checked frame is saved in captures/<run>/drone<i+1>/yolo_frames/;
  * waits for START from the PC so the 6 drones take off one after another,
    and obeys rtb / land;
  * AREA MAP mission (plan "mission": "area_map", PC: run_area_map.py --pi-ip ...):
    no YOLO; flies its rows and takes level pictures by distance, each matched to the
    pose at the frame's render time (pi_map_capture.py), saves them and sends them to
    the PC, which stitches all 6 drones into one field picture.

Plan, START, camera frames and box alerts also travel over a direct UDP link
to the PC (swarm_udp.py, port 8990), so everything works with WSL NAT, where
ROS 2 topics cannot cross between WSL and the Pi.

Usage
  python3 pi_drone_node.py --drone 0                              # plan + START from the PC
  python3 pi_drone_node.py --drone 0 --plan survey_launch.json    # plan from file, START from the PC
  (or ./run_pi.sh, which also starts MicroXRCEAgent)
"""

from __future__ import annotations

import argparse
import csv
import io
import json
import math
import os
import socket
import sys
import threading
import time
import traceback
from datetime import datetime
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from gz_compat import apply_protobuf_compat  # noqa: E402

apply_protobuf_compat()

import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition  # noqa: E402
from sensor_msgs.msg import CompressedImage  # noqa: E402
from std_msgs.msg import String  # noqa: E402

import swarm_protocol as sp  # noqa: E402
import swarm_udp as su  # noqa: E402
import pi_map_capture as pmc  # noqa: E402
from drone_controller import PX4_QOS, DroneController  # noqa: E402
from ros_thread_spin import install_thread_safe_spin  # noqa: E402

try:
    import box_detector
except Exception as exc:  # numpy missing etc.
    print(f"⚠️  box_detector unavailable: {exc}")
    box_detector = None

# Same rules as multi_drone_script/collision_avoidance.py, but in world frame.
SAFETY_BOX_M = 2.0
ALTITUDE_STEP_M = 2.0
MAX_ALTITUDE_STEPS = 4
CONFLICT_DELAY_S = 3.0
OTHERS_FRESH_S = 3.0
WAYPOINT_TOLERANCE_M = 2.5
WAYPOINT_TIMEOUT_S = 180.0
MIN_YOLO_REST_S = 0.3        # CPU rest between YOLO frames (Pi: ~1.2 s per frame)
CARROT_MAX_LEAD_M = 6.0      # the row setpoint waits for the drone if it falls this far behind
PX4_GAP_WARN_S = 2.0
REENGAGE_NAV_STATES = {0, 1, 2, 4}   # manual / altitude / position / hold (offboard-loss failsafe)         # log when no PX4 data arrives for this long


def log(msg: str) -> None:
    print(f"[{datetime.now().strftime('%H:%M:%S')}] {msg}", flush=True)


# ═══ ROS 2 link to the rest of the swarm ══════════════════════════════════
class PiLink(Node):
    """Swarm-level topics. PX4 flight topics live in DroneController."""

    def __init__(self, index: int, num_drones: int, plan_from_file: dict | None):
        super().__init__(f"pi_swarm_link_px4_{index}")
        self.index = index
        self.name = sp.drone_name(index)
        self.ctrl: DroneController | None = None

        self.my_plan = plan_from_file
        self.plan_source = "file" if plan_from_file else None
        self.start_requested = False
        self.start_delay_s = 0.0
        self.survey_go = False          # PC: every drone is on its patch, survey now
        self.rtb_requested = False
        self.land_requested = False
        self.box_found: dict | None = None
        self.status = "waiting_px4"
        self.position_valid = False
        self.last_px4_rx = 0.0

        self._frame_lock = threading.Lock()
        self._latest_jpeg: bytes | None = None
        self._latest_stamp: float | None = None     # PC wall-clock render time of the frame
        self._latest_arrived = 0.0
        self.frame_count = 0
        self.map_mode = False                       # area-map mission: no YOLO, map pictures
        self.map_sender = None
        self.poses = pmc.PoseHistory()
        self.clock = pmc.ClockSync()
        self._tsync_at = 0.0
        self.others: dict[str, dict] = {}

        self._state_pub = self.create_publisher(String, sp.swarm_state_topic(index), sp.STATE_QOS)
        self._box_pub = self.create_publisher(String, sp.BOX_FOUND_TOPIC, sp.LATCHED_QOS)
        self.create_subscription(String, sp.ASSIGNMENT_TOPIC, self._on_assignment, sp.LATCHED_QOS)
        self.create_subscription(String, sp.COMMAND_TOPIC, self._on_command, sp.LATCHED_QOS)
        self.create_subscription(String, sp.BOX_FOUND_TOPIC, self._on_box_found, sp.LATCHED_QOS)
        for other in range(num_drones):
            if other != index:
                self.create_subscription(String, sp.swarm_state_topic(other), self._on_other_state, sp.STATE_QOS)
        self.create_subscription(CompressedImage, sp.camera_topic(index), self._on_camera, sp.CAMERA_QOS)
        self.create_subscription(
            VehicleLocalPosition, f"/px4_{index}/fmu/out/vehicle_local_position_v1",
            self._on_local_position, PX4_QOS,
        )
        self.create_subscription(
            VehicleAttitude, f"/px4_{index}/fmu/out/vehicle_attitude",
            lambda m: self.poses.add_q(time.time(), m.q), PX4_QOS,
        )
        self.create_timer(0.5, self.publish_state)

    # ── UDP link to the PC (works when ROS 2 cannot cross WSL NAT) ──────
    def start_udp(self, port: int):
        try:
            self._udp = su.make_socket(port)
        except OSError as exc:
            raise SystemExit(f"❌ UDP port {port} for the PC link is busy ({exc}). Is another "
                             f"pi_drone_node running? Stop it, or use --link-port N on both sides.")
        self._udp_peer = None
        self._udp_images = su.Assembler()
        self.udp_rx = 0
        self._box_sent_udp_at = 0.0
        threading.Thread(target=self._udp_loop, name="pi_udp_link", daemon=True).start()
        log(f"🔗 UDP link to the PC listening on port {port} (PC: run_five_plus_pi.py --pi-ip <this Pi>)")

    def _udp_loop(self):
        while rclpy.ok():
            try:
                packet, addr = self._udp.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                time.sleep(0.2)
                continue
            parsed = su.parse(packet, self._udp_images, addr)
            if not parsed:
                if su.is_old_version(packet) and not getattr(self, "_old_warned", False):
                    self._old_warned = True
                    log("⚠️  The PC runs the OLD link code (swarm_udp.py). Update the PC copy too.")
                continue
            if self._udp_peer != addr:
                log(f"🔗 PC link connected from {addr[0]}:{addr[1]}")
                self._udp_peer = addr
            self.udp_rx += 1
            if parsed[0] == "image":
                if parsed[1] == self.index:
                    self._set_frame(parsed[2], parsed[3] if len(parsed) > 3 else None)
                continue
            _, kind, data = parsed
            if kind == "tsync":
                self.clock.on_reply(data)
                continue
            if kind == "mapshot_ack":
                if self.map_sender is not None:
                    self.map_sender.ack(data)
                continue
            if kind == "assignment":
                self.apply_assignment(data)
            elif kind == "command":
                self.apply_command(data)
            elif kind == "box":
                self.apply_box(data)
            elif kind == "state":
                self.apply_other_state(data)

    def _udp_send(self, kind: str, data: dict):
        if getattr(self, "_udp", None) is None or self._udp_peer is None:
            return
        su.send_all(self._udp, su.pack_json(kind, data), self._udp_peer)

    # ── incoming ─────────────────────────────────────────────────────────
    def _on_assignment(self, msg: String):
        self.apply_assignment(sp.decode(msg.data))

    def apply_assignment(self, data: dict | None):
        if not data:
            return
        if self.plan_source == "file":
            return  # --plan given explicitly: keep it
        mine = sp.plan_for_drone(data, self.index)
        if mine is None:
            log(f"⚠️  /swarm/assignment has no patch for /px4_{self.index}")
            return
        if self.my_plan != mine:
            self.my_plan = mine
            self.plan_source = "topic"
            self.map_mode = mine.get("mission") == "area_map"
            what = "AREA MAP" if self.map_mode else "area"
            log(f"📋 Plan received from PC: {what} {mine['area']} rows {mine['first_row']}-{mine['last_row']} "
                f"({len(mine['waypoints_world']) } waypoints, {mine['altitude_m']} m)")

    def _on_command(self, msg: String):
        self.apply_command(sp.decode(msg.data))

    def apply_command(self, data: dict | None):
        if not data or not sp.command_targets(data, self.name):
            return
        cmd = str(data.get("cmd", "")).lower()
        if cmd == "start" and not self.start_requested:
            self.start_requested = True
            delays = data.get("delays") or {}
            self.start_delay_s = float(delays.get(self.name, data.get("delay_s", 0.0)) or 0.0)
            log(f"▶️  PC says START (my take-off slot: +{self.start_delay_s:.0f}s)")
        elif cmd == "survey" and not self.survey_go:
            self.go_time = time.time()
            self.survey_go = True
            if not self.start_requested:
                self.start_requested = True      # START was lost: take off now
            log("🚦 PC says GO: all drones are on their patches — survey starts together")
        elif cmd == "rtb" and not self.rtb_requested:
            self.rtb_requested = True
            log("🏠 PC says RETURN TO BASE")
        elif cmd == "land" and not self.land_requested:
            self.land_requested = True
            log("🛬 PC says LAND NOW")

    def _on_box_found(self, msg: String):
        self.apply_box(sp.decode(msg.data))

    def apply_box(self, data: dict | None):
        if not data or self.box_found is not None:
            return
        if data.get("source") == "pi" and data.get("finder") == self.name:
            return  # our own announcement
        self.box_found = data
        log(f"📦 Box found by {data.get('finder')} — returning to base camp")

    def _on_other_state(self, msg: String):
        self.apply_other_state(sp.decode(msg.data))

    def apply_other_state(self, data: dict | None):
        if not data or not data.get("drone") or data.get("drone") == self.name:
            return
        data["_rx"] = time.time()
        self.others[str(data["drone"])] = data

    def _on_camera(self, msg: CompressedImage):
        self._set_frame(bytes(msg.data))

    def _set_frame(self, jpeg: bytes, stamp: float | None = None):
        with self._frame_lock:
            self._latest_jpeg = jpeg
            self._latest_stamp = stamp
            self._latest_arrived = time.time()
            self.frame_count += 1

    def _on_local_position(self, msg: VehicleLocalPosition):
        self.position_valid = bool(msg.xy_valid and msg.z_valid)
        self.last_px4_rx = time.time()
        self.poses.add_pos(self.last_px4_rx, msg.x, msg.y, msg.z)

    # ── outgoing ─────────────────────────────────────────────────────────
    def latest_frame(self) -> tuple[bytes | None, int]:
        with self._frame_lock:
            return self._latest_jpeg, self.frame_count

    def latest_frame_stamped(self):
        """-> (jpeg, count, PC render time or None, arrival time on the Pi)"""
        with self._frame_lock:
            return self._latest_jpeg, self.frame_count, self._latest_stamp, self._latest_arrived

    def world_xy(self, north: float, east: float):
        if not self.my_plan:
            return None
        return sp.local_to_world(self.my_plan["spawn_x"], self.my_plan["spawn_y"], north, east)

    def publish_state(self):
        ctrl = self.ctrl
        if ctrl is None:
            return
        x, y, z = float(ctrl.current_x), float(ctrl.current_y), float(ctrl.current_z)
        payload = {
            "drone": self.name,
            "patch": int(self.my_plan["patch_id"]) if self.my_plan else self.index + 1,
            "x": round(x, 2),
            "y": round(y, 2),
            "altitude": round(-z, 2),
            "status": self.status,
            "source": "pi",
        }
        world = self.world_xy(x, y)
        if world:
            payload["east"], payload["north"] = round(world[0], 2), round(world[1], 2)
        msg = String()
        msg.data = sp.encode(payload)
        self._state_pub.publish(msg)
        self._udp_send("state", payload)
        if time.time() - self._tsync_at >= 1.0:      # clock offset to the PC (map picture poses)
            self._tsync_at = time.time()
            self._udp_send("tsync", self.clock.ping_payload())
        # Our own box alert is repeated every second over UDP until the run ends (like a latched topic).
        box = self.box_found
        if box and box.get("finder") == self.name and time.time() - getattr(self, "_box_sent_udp_at", 0) >= 1.0:
            self._box_sent_udp_at = time.time()
            self._udp_send("box", box)

    def publish_box(self, detections: list[dict]):
        ctrl = self.ctrl
        payload = {
            "finder": self.name,
            "source": "pi",
            "index": self.index,
            "time": time.time(),
            "detections": detections[:5],
        }
        if ctrl is not None:
            world = self.world_xy(ctrl.current_x, ctrl.current_y)
            if world:
                payload["east"], payload["north"] = round(world[0], 2), round(world[1], 2)
        self.box_found = payload
        msg = String()
        msg.data = sp.encode(payload)
        self._box_pub.publish(msg)
        self._box_sent_udp_at = time.time()
        self._udp_send("box", payload)

    def others_world(self) -> list[tuple[str, float, float, float]]:
        now = time.time()
        out = []
        for name, data in list(self.others.items()):
            if now - data.get("_rx", 0) > OTHERS_FRESH_S:
                continue
            if data.get("east") is None or data.get("north") is None:
                continue
            out.append((name, float(data["east"]), float(data["north"]), float(data.get("altitude") or 0.0)))
        return out


# ═══ Flight ═══════════════════════════════════════════════════════════════
class PiMission:
    def __init__(self, ctrl: DroneController, link: PiLink, args: argparse.Namespace, capture_dir: Path):
        self.ctrl = ctrl
        self.link = link
        self.args = args
        self.capture_dir = capture_dir
        self.stop = threading.Event()
        self._offboard_lost_at = None
        self._offboard_try_at = 0.0

    # flags
    def aborted(self) -> bool:
        return self.link.land_requested or self.stop.is_set()

    def recalled(self) -> bool:
        return self.link.rtb_requested or self.link.box_found is not None

    def _sleep(self, seconds: float, honor_recall: bool = True) -> bool:
        end = time.time() + max(0.0, seconds)
        while time.time() < end:
            if self.aborted() or (honor_recall and self.recalled()):
                return False
            time.sleep(0.1)
        return True

    def run(self):
        try:
            self._run()
        except Exception as exc:
            log(f"❌ Mission failed: {exc}")
            traceback.print_exc()
            self.link.status = "failed"
            try:
                self._land()
            except Exception:
                pass

    def _run(self):
        ctrl, link = self.ctrl, self.link
        i = link.index

        # 1. PX4 link
        last = 0.0
        while not (ctrl.nav_state != 0 and link.position_valid):
            if self.aborted():
                link.status = "done_on_ground"
                return
            if time.time() - last > 10:
                log(f"⏳ Waiting for PX4 on /px4_{i}/fmu/out/... (agent running? PC relay "
                    f"sending to this Pi?) nav={ctrl.nav_state} pos_valid={link.position_valid}")
                last = time.time()
            time.sleep(0.2)
        log(f"✅ PX4 /px4_{i} connected: nav={ctrl.nav_state} arm={ctrl.arm_state} "
            f"pose=({ctrl.current_x:.2f},{ctrl.current_y:.2f},{ctrl.current_z:.2f})")
        time.sleep(2.0)

        # 2. Plan
        link.status = "waiting_plan"
        last = 0.0
        while link.my_plan is None:
            if self.aborted():
                link.status = "done_on_ground"
                return
            if time.time() - last > 10:
                log("⏳ Waiting for /swarm/assignment from the PC (or restart with --plan survey_launch.json)")
                last = time.time()
            time.sleep(0.2)
        plan = link.my_plan
        waypoints = [
            sp.world_to_local(plan["spawn_x"], plan["spawn_y"], x, y) for x, y in plan["waypoints_world"]
        ]
        altitude = float(self.args.altitude or plan["altitude_m"])
        log(f"📋 Patch {plan['patch_id']} ({plan['drone_id']}): rows {plan['first_row']}-{plan['last_row']}, "
            f"{len(waypoints)} waypoints at {altitude:.1f} m, spawn ({plan['spawn_x']}, {plan['spawn_y']}) "
            f"[plan from {link.plan_source}]")

        # 3. Start signal
        link.status = "ready"
        if self.args.start == "command":
            log("✅ Ready. Waiting for START from the PC (all drones take off in order)")
            last = time.time()
            while not link.start_requested:
                if self.aborted():
                    link.status = "done_on_ground"
                    return
                if time.time() - last > 15:
                    log("⏳ Still waiting for START from the PC (PC log should show 'Pi drone status: ready')")
                    last = time.time()
                time.sleep(0.2)
        delay = link.start_delay_s + float(self.args.start_delay)
        if delay > 0:
            log(f"⏳ Take-off in {delay:.0f}s")
        if not self._sleep(delay) or self.recalled():
            log("Mission cancelled before take-off — staying on the ground")
            link.status = "done_on_ground"
            return

        # 4. Take-off
        home = (float(ctrl.current_x), float(ctrl.current_y))
        link.status = "takeoff"
        log(f"🚀 Take-off to {altitude:.1f} m")
        ok = ctrl.takeoff(altitude)
        if not ok and not self.aborted():
            log("Take-off not confirmed — retrying once")
            ok = ctrl.takeoff(altitude)
        if not ok:
            log("❌ PX4 did not accept offboard + arm")
            link.status = "failed"
            self._land()
            return
        # Same as the PC drones: leave for the patch 2 s after take-off and climb on the way,
        # so the take-off order (Pi first, then the PC drones every 3 s) stays in step.
        end = time.time() + 2.0
        while time.time() < end and not self.aborted():
            time.sleep(0.1)

        # 5. Fly to my patch (first waypoint), full speed
        link.status = "transit"
        reached = 0
        north, east = waypoints[0]
        z = self._safe_z(north, east, -altitude)
        arrived = False
        if z is not None and not (self.aborted() or self.recalled()):
            log(f"➡️  Flying to my patch: waypoint 1/{len(waypoints)} NED ({north:.1f}, {east:.1f}) alt {-z:.1f} m")
            ctrl.go_to(north, east, z)
            arrived = self._wait_reached(north, east)
        if arrived:
            reached = 1
            self._save_frame("wp1")

        # 6. Hover there until every drone is on its patch (PC sends GO)
        go = arrived and not (self.aborted() or self.recalled())
        if go and link.map_mode:
            # AREA MAP: first picture now, hovering, so the rows start right at GO
            # together with the PC drones (Wi-Fi frames make it slower than on the PC)
            self._map_capture_start(waypoints, plan)
        if go and self.args.start == "command":
            go = self._wait_for_go()

        # 7. Survey rows, all drones together
        if go and link.map_mode:
            link.status = "survey"
            reached = self._map_rows(waypoints, -altitude, plan)
        elif go:
            link.status = "survey"
            log(f"🔎 Survey: {len(waypoints) - 1} more waypoint(s) at {self.args.survey_speed:g} m/s, YOLO on")
        for n, (north, east) in enumerate(waypoints):
            if n == 0 or link.map_mode:
                continue
            if not go or self.aborted() or self.recalled():
                break
            z = self._safe_z(north, east, -altitude)
            if z is None:
                break
            log(f"➡️  Waypoint {n + 1}/{len(waypoints)} NED ({north:.1f}, {east:.1f}) alt {-z:.1f} m")
            if self.args.survey_speed <= 0:
                ctrl.go_to(north, east, z)
                arrived = self._wait_reached(north, east)
            else:
                arrived = self._fly_slow(north, east, z, self.args.survey_speed)
            if arrived:
                reached += 1
                self._save_frame(f"wp{n + 1}")
        log(f"Survey: {reached}/{len(waypoints)} waypoints reached"
            + (" — recalled (box found)" if link.box_found else "")
            + (" — recalled by PC" if link.rtb_requested and not link.box_found else ""))

        # 8. Return to spawn and land
        if not self.aborted():
            link.status = "rtb"
            log("🏠 Returning to spawn point")
            ctrl.go_to(home[0], home[1], -altitude)
            self._wait_reached(home[0], home[1], honor_recall=False)
        self._land()

    def _map_spin(self):
        self._keep_offboard()
        rclpy.spin_once(self.ctrl, timeout_sec=0.05)

    def _map_stop(self) -> bool:
        return self.aborted() or self.recalled()

    def _map_capture_start(self, waypoints, plan: dict):
        """Before GO: set up the map pictures and take the first one at the row-1 start."""
        mc = pmc.MapCapture(self.link, self.ctrl, self.capture_dir, plan, log)
        self.link.map_sender = mc.sender
        self.map_capture = mc
        first = int(plan.get("first_row") or 1)
        ok = mc.settle_shoot(waypoints[0], first, "row_start", self._map_spin, self._map_stop)
        log(f"📸 First map picture at the start of row {first}: {'ok' if ok else 'not taken (no frame yet)'}")

    def _map_rows(self, waypoints, z: float, plan: dict) -> int:
        """AREA MAP: fly the rows (pairs of waypoints) and take pictures along them."""
        ctrl, link = self.ctrl, self.link
        speed = float((plan.get("map") or {}).get("speed_m_s") or self.args.survey_speed or 3.0)
        mc = getattr(self, "map_capture", None)
        if mc is None:
            mc = pmc.MapCapture(link, ctrl, self.capture_dir, plan, log)
            link.map_sender = mc.sender
            self.map_capture = mc
        n_rows = len(waypoints) // 2
        first = int(plan.get("first_row") or 1)
        offset, delay = link.clock.best()
        log(f"🗺️  AREA MAP: {n_rows} row(s) at {speed:g} m/s, picture every ~{mc.interval(z):.1f} m "
            f"(clock offset PC-Pi {offset * 1000:+.0f} ms, link {delay * 1000:.0f} ms)")

        spin, stop = self._map_spin, self._map_stop
        reached = 1
        for r in range(n_rows):
            (an, ae), (bn, be) = waypoints[2 * r], waypoints[2 * r + 1]
            row_no = first + r
            if r > 0 and not self._fly_slow(an, ae, z, speed):      # over to the next row
                break
            mc.begin_row((an, ae), (bn, be), row_no)
            ok = self._fly_slow(bn, be, z, speed, on_tick=mc.tick)
            shots = mc.end_row()
            if not ok:
                break
            # exactly ROW_END_HOLD_S at every row end, like the PC drones: same pace for all
            end_ok = mc.settle_shoot((bn, be), row_no, "row_end", spin, stop, hold_s=pmc.ROW_END_HOLD_S)
            reached += 2 if r else 1
            go_t = getattr(link, "go_time", None) or time.time()
            log(f"✅ Row {row_no} done: {shots + int(end_ok)} pictures ({time.time() - go_t:.0f}s after GO)")
            if stop():
                break
        log(f"🗺️  {mc.summary()}")
        return reached

    def _keep_offboard(self):
        """Put PX4 back in OFFBOARD if it left it while flying.

        If the link PX4 <-> agent on this Pi stalls (Wi-Fi gap, CPU overload), PX4 stops
        getting setpoints, leaves OFFBOARD and hovers (failsafe). When the link is back it
        stays in that mode and ignores our setpoints, so the drone would hang there.
        """
        ctrl = self.ctrl
        now = time.time()
        if ctrl.is_offboard():
            if self._offboard_lost_at is not None:
                log(f"✅ OFFBOARD back after {now - self._offboard_lost_at:.0f}s — continuing the mission")
                self._offboard_lost_at = None
            return
        if not ctrl.is_armed() or abs(ctrl.current_z) < 1.0 or self.stop.is_set():
            return
        if ctrl.nav_state not in REENGAGE_NAV_STATES:
            return   # PX4 is in RTL / LAND (e.g. sent by the PC as a safety net): let it fly home
        if self._offboard_lost_at is None:
            self._offboard_lost_at = now
            log(f"⚠️  PX4 left OFFBOARD (nav={ctrl.nav_state}) — the PX4 link stalled? Re-engaging OFFBOARD")
        if now - self._offboard_try_at >= 1.0:
            self._offboard_try_at = now
            if not ctrl.active:
                ctrl.start_streaming()
            ctrl.engage_offboard()

    def _wait_for_go(self) -> bool:
        """Hover at the patch start until the PC says all drones are on their patches."""
        link, ctrl = self.link, self.ctrl
        link.status = "on_station"
        log("📍 On my patch — hovering until all drones are on theirs (PC sends GO)")
        start = last = time.time()
        while not link.survey_go:
            if self.aborted() or self.recalled():
                return False
            if time.time() - start > self.args.station_timeout:
                log(f"⚠️  No GO from the PC after {self.args.station_timeout:.0f}s — returning to base")
                return False
            if time.time() - last > 15:
                waiting = sorted(n for n, d in link.others.items()
                                 if d.get("status") not in sp.STATION_STATUSES and d.get("status"))
                log("⏳ Still waiting for GO" + (f" (not on patch yet: {', '.join(waiting)})" if waiting else ""))
                last = time.time()
            self._keep_offboard()
            rclpy.spin_once(ctrl, timeout_sec=0.0)   # keep streaming the hover setpoint,
            time.sleep(0.02)                         # but leave the spin lock free for the link node
        return True

    def _safe_z(self, north: float, east: float, z: float):
        """Climb above another drone near the target, like FleetRegistry, in world frame."""
        target = self.link.world_xy(north, east)
        others = self.link.others_world()
        if target is None or not others:
            return z
        for step in range(MAX_ALTITUDE_STEPS + 1):
            zt = z - step * ALTITUDE_STEP_M
            alt = -zt
            blocked = [
                name for name, oe, on, oalt in others
                if abs(oe - target[0]) < SAFETY_BOX_M and abs(on - target[1]) < SAFETY_BOX_M
                and abs(oalt - alt) < SAFETY_BOX_M
            ]
            if not blocked:
                if step:
                    log(f"↕️  Climbing to {alt:.1f} m to clear another drone at the waypoint")
                return zt
        log(f"⏸️  Waypoint blocked by another drone — waiting {CONFLICT_DELAY_S:.0f}s")
        if not self._sleep(CONFLICT_DELAY_S):
            return None
        return z

    def _fly_slow(self, north: float, east: float, z: float, speed: float, on_tick=None) -> bool:
        """Fly a survey row at `speed` m/s: the position setpoint (carrot) slides along the row.

        PX4 offboard position control alone flies at full speed (~12 m/s); then the camera
        footprint (~10 m) passes faster than YOLO can check frames and the box can be missed.
        """
        ctrl = self.ctrl
        sx, sy = float(ctrl.current_x), float(ctrl.current_y)
        dx, dy = north - sx, east - sy
        dist = math.hypot(dx, dy)
        ctrl.go_to(sx, sy, z)                      # start streaming at the current point, survey altitude
        done = 0.0                                 # metres of the row covered by the setpoint
        last = time.time()
        while rclpy.ok():
            if self.aborted() or self.recalled():
                ctrl.hold()                         # stop here; the caller returns to base
                return False
            self._keep_offboard()
            now = time.time()
            cx, cy = sx + dx * (done / dist if dist > 0.01 else 1.0), sy + dy * (done / dist if dist > 0.01 else 1.0)
            lag = math.hypot(ctrl.current_x - cx, ctrl.current_y - cy)
            # Move the setpoint on only while the drone keeps up (not during a PX4 link gap /
            # failsafe hover), so no part of the row is skipped.
            if lag < CARROT_MAX_LEAD_M and ctrl.is_offboard():
                done = min(dist, done + speed * (now - last))
            last = now
            f = 1.0 if dist < 0.01 else done / dist
            # Same fields go_to() sets, updated quietly 10x per second (go_to logs every call).
            ctrl._hold_x, ctrl._hold_y, ctrl.takeoff_alt = sx + dx * f, sy + dy * f, z
            rclpy.spin_once(ctrl, timeout_sec=0.05 if on_tick else 0.1)
            if on_tick is not None:
                on_tick()
            if f >= 1.0:
                break
        return self._wait_reached(north, east)

    def _wait_reached(self, north: float, east: float, honor_recall: bool = True) -> bool:
        end = time.time() + WAYPOINT_TIMEOUT_S
        while time.time() < end and rclpy.ok():
            if self.aborted() or (honor_recall and self.recalled()):
                return False
            self._keep_offboard()
            rclpy.spin_once(self.ctrl, timeout_sec=0.1)
            if self.ctrl.reached_position(north, east, WAYPOINT_TOLERANCE_M):
                return True
        log(f"⚠️  Timeout waiting for ({north:.1f}, {east:.1f})")
        return False

    def _land(self, timeout: float = 50.0):
        """Same sequence as multi_drone_script/mission_logic.land_and_wait."""
        ctrl = self.ctrl
        self.link.status = "landing"
        log("🛬 Landing...")
        try:
            if ctrl.is_armed() or abs(ctrl.current_z) > 0.4:
                if abs(ctrl.current_z) > 1.0 and ctrl.is_offboard():
                    ctrl.go_to(ctrl.current_x, ctrl.current_y, -0.6)
                    end = time.time() + 20.0
                    while time.time() < end and rclpy.ok():
                        rclpy.spin_once(ctrl, timeout_sec=0.1)
                        if abs(ctrl.current_z) <= 0.9:
                            break
                ctrl.land()
                end = time.time() + timeout
                last_land = time.time()
                while time.time() < end and rclpy.ok():
                    rclpy.spin_once(ctrl, timeout_sec=0.1)
                    if not ctrl.is_armed():
                        break
                    if abs(ctrl.current_z) < 0.25:
                        ctrl.disarm(force=True)
                    if time.time() - last_land >= 3.0 and ctrl.is_armed():
                        ctrl.land()
                        last_land = time.time()
                if ctrl.is_armed():
                    ctrl.disarm(force=True)
                    for _ in range(15):
                        rclpy.spin_once(ctrl, timeout_sec=0.1)
            log(f"✅ On the ground (armed={ctrl.is_armed()} z={ctrl.current_z:.2f})")
        finally:
            ctrl.stop_streaming()
            if self.link.status != "failed":
                self.link.status = "landed"

    def _save_frame(self, label: str):
        jpeg, count = self.link.latest_frame()
        if jpeg is None:
            return
        path = self.capture_dir / f"{label}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.jpg"
        try:
            path.write_bytes(jpeg)
        except OSError:
            pass


# ═══ Onboard YOLO ═════════════════════════════════════════════════════════
class BoxWatcher(threading.Thread):
    """Run the trained box YOLO on the newest camera frame while surveying.

    Every checked frame is saved (with the YOLO boxes drawn) in
    captures/<run>/drone<i+1>/yolo_frames/ and listed in yolo_log.csv, so you can
    see on the Pi that it received the camera and ran the model.
    """

    def __init__(self, link: PiLink, ctrl: DroneController, capture_dir: Path, enabled: bool,
                 period_s: float, save_every: int = 1, threads: int = 0):
        super().__init__(name="box_watcher", daemon=True)
        self.link = link
        self.ctrl = ctrl
        self.capture_dir = capture_dir
        self.enabled = enabled
        self.period_s = period_s
        self.save_every = max(0, int(save_every))
        self.threads = max(0, int(threads))
        self.frames_dir = capture_dir / "yolo_frames"
        self.csv_path = capture_dir / "yolo_log.csv"
        self.stop_event = threading.Event()
        self.frames = 0
        self.hits_total = 0

    def _record(self, rgb, hits: list[dict], dt: float, frame_no: int):
        """Save the annotated frame and one CSV line."""
        best = max((float(h.get("confidence", 0)) for h in hits), default=0.0)
        name = ""
        if self.save_every and (hits or frame_no % self.save_every == 0):
            name = f"frame_{frame_no:04d}_{'HIT' if hits else 'nohit'}.jpg"
            try:
                box_detector.save_annotated_rgb(rgb, hits, self.frames_dir / name)
            except Exception as exc:
                log(f"could not save {name}: {exc}")
                name = ""
        new = not self.csv_path.exists()
        try:
            with self.csv_path.open("a", newline="") as fh:
                w = csv.writer(fh)
                if new:
                    w.writerow(["frame", "time", "hits", "best_conf", "yolo_ms", "north", "east", "alt_m", "image"])
                w.writerow([frame_no, datetime.now().strftime("%H:%M:%S"), len(hits), f"{best:.2f}",
                            f"{dt * 1000:.0f}", f"{self.ctrl.current_x:.1f}", f"{self.ctrl.current_y:.1f}",
                            f"{-self.ctrl.current_z:.1f}", name])
        except OSError:
            pass

    def run(self):
        if not self.enabled:
            log("YOLO disabled (--no-detect)")
            return
        if box_detector is None:
            return
        model = box_detector.get_yolo()
        if model is None:
            log(f"⚠️  YOLO not available on the Pi ({box_detector.yolo_status()}). "
                "Install with: pip3 install --user ultralytics 'numpy<2'. Flying without box detection.")
            return
        import numpy as np
        from PIL import Image as PILImage
        # YOLO must never starve the PX4 link (MicroXRCEAgent) or the flight loop:
        # low priority (this thread and the torch threads it starts) and one core left free.
        try:
            os.nice(10)
        except OSError:
            pass
        threads = self.threads or max(1, (os.cpu_count() or 4) - 1)
        try:
            import torch
            torch.set_num_threads(threads)
        except Exception:
            pass
        t0 = time.time()
        try:   # the first inference is slow (~10 s on a Pi): do it now, not over the box
            box_detector.detect_image(np.zeros((480, 640, 3), dtype=np.uint8), use_yolo=True)
        except Exception:
            pass
        log(f"🧠 YOLO ready: {box_detector.yolo_status()} (warm-up {time.time() - t0:.1f}s, "
            f"{threads} CPU thread(s), low priority)")

        self.frames_dir.mkdir(parents=True, exist_ok=True)
        log(f"📷 YOLO frames are saved in {self.frames_dir}")
        last_count = -1
        frames = 0
        warned_no_frames = False
        survey_since = None
        while not self.stop_event.is_set():
            surveying = (self.link.status == "survey" and abs(self.ctrl.current_z) > 3.0
                         and not self.link.map_mode)
            if not surveying or self.link.box_found is not None:
                survey_since = None
                self.stop_event.wait(0.5)
                continue
            survey_since = survey_since or time.time()
            jpeg, count = self.link.latest_frame()
            if jpeg is None or count == last_count:
                if jpeg is None and not warned_no_frames and time.time() - survey_since > 10:
                    log(f"⚠️  No camera frames on {sp.camera_topic(self.link.index)} — is camera_relay.py "
                        "running on the PC and can ROS 2 reach this Pi? Flying without detection.")
                    warned_no_frames = True
                self.stop_event.wait(0.2)
                continue
            last_count = count
            t0 = time.time()
            try:
                rgb = np.asarray(PILImage.open(io.BytesIO(jpeg)).convert("RGB"))
                hits = box_detector.detect_image(rgb, use_yolo=True)
            except Exception as exc:
                log(f"YOLO error: {exc}")
                self.stop_event.wait(1.0)
                continue
            dt = time.time() - t0
            frames += 1
            self.frames = frames
            self.hits_total += 1 if hits else 0
            self._record(rgb, hits, dt, frames)
            if frames == 1 or frames % 10 == 0:
                log(f"🧠 YOLO frame {frames}: {len(hits)} hit(s) in {dt * 1000:.0f} ms "
                    f"(saved in {self.frames_dir.name}/)")
            whole = sp.whole_in_frame(hits, rgb.shape[1], rgb.shape[0])
            if hits and not box_detector.detections_are_target(whole) and box_detector.detections_are_target(hits):
                log(f"🧠 YOLO frame {frames}: box-like hit cut by the image edge — ignored (needs the whole box)")
            if box_detector.detections_are_target(whole):
                hits = whole
                stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                dest = self.capture_dir / f"yolo_hit_{stamp}_bbox.png"
                try:
                    box_detector.save_annotated_rgb(rgb, hits, dest)
                except Exception:
                    pass
                self.link.publish_box(hits)
                best = max(hits, key=lambda h: h.get("confidence", 0))
                log(f"📦 BOX DETECTED on the Pi (conf {best.get('confidence', 0):.2f}) — "
                    f"/swarm/box_found sent, returning to base. Image: {dest}")
            self.stop_event.wait(max(MIN_YOLO_REST_S, self.period_s - dt))


# ═══ main ═════════════════════════════════════════════════════════════════
def load_plan_file(path: Path, index: int) -> dict:
    data = json.loads(path.read_text(encoding="utf-8"))
    mine = sp.plan_for_drone(data, index)
    if mine is None:
        raise SystemExit(f"{path} has no patch with waypoints for drone index {index}")
    return mine


def main() -> int:
    parser = argparse.ArgumentParser(description="Fly one swarm drone from the Raspberry Pi")
    parser.add_argument("--drone", type=int, default=0, help="PX4 instance index (namespace /px4_<i>)")
    parser.add_argument("--num-drones", type=int, default=6, help="Swarm size (to listen to the others)")
    parser.add_argument("--plan", type=Path, help="survey_launch.json copied from the PC (else wait for /swarm/assignment)")
    parser.add_argument("--start", choices=["auto", "command"], default="command",
                        help="command (default): wait for START from the PC so all 6 drones take off in order; "
                             "auto: take off as soon as PX4 + plan are ready")
    parser.add_argument("--link-port", type=int, default=su.DEFAULT_PORT,
                        help=f"UDP port of the PC link (default {su.DEFAULT_PORT}, 0 = off)")
    parser.add_argument("--save-frames", type=int, default=1,
                        help="Save every Nth YOLO frame in captures/.../yolo_frames (1 = all, 0 = only hits list)")
    parser.add_argument("--start-delay", type=float, default=0.0, help="Extra seconds before take-off")
    parser.add_argument("--altitude", type=float, default=None, help="Override survey altitude (m)")
    parser.add_argument("--station-timeout", type=float, default=300.0,
                        help="max seconds to hover on the patch waiting for GO from the PC (then return to base)")
    parser.add_argument("--survey-speed", type=float, default=3.0,
                        help="Speed along the survey rows in m/s, slow enough for YOLO on the Pi "
                             "to check every spot (default 3; 0 = PX4 full speed)")
    parser.add_argument("--no-detect", action="store_true", help="Do not run YOLO on the Pi")
    parser.add_argument("--detect-period", type=float, default=1.0, help="Seconds between YOLO runs")
    parser.add_argument("--yolo-threads", type=int, default=0,
                        help="CPU threads for YOLO (default: all cores but one, so PX4 link keeps running)")
    parser.add_argument("--linger", type=float, default=10.0, help="Seconds to keep publishing after landing")
    args = parser.parse_args()

    index = int(args.drone)
    plan = load_plan_file(args.plan, index) if args.plan else None

    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)  # Ctrl+C -> land first
    except (ImportError, TypeError):
        rclpy.init()
    install_thread_safe_spin()

    run_id = datetime.now().strftime("%Y%m%d_%H%M%S")
    capture_dir = HERE / "captures" / run_id / f"drone{index + 1}"
    capture_dir.mkdir(parents=True, exist_ok=True)

    ctrl = DroneController(
        namespace=f"/px4_{index}",
        target_sys=index + 1,          # MAV_SYS_ID of PX4 instance i is i+1
        drone_label=f"Pi drone {index}",
        instance_id=index,
        capture_dir=str(capture_dir),
    )
    link = PiLink(index, args.num_drones, plan)
    link.ctrl = ctrl
    if args.link_port:
        link.start_udp(args.link_port)
    mission = PiMission(ctrl, link, args, capture_dir)
    watcher = BoxWatcher(link, ctrl, capture_dir, not args.no_detect, args.detect_period, args.save_frames,
                         args.yolo_threads)

    log(f"🍓 Raspberry Pi drone node for /px4_{index} (captures: {capture_dir})")
    flight = threading.Thread(target=mission.run, name="pi_mission", daemon=True)
    flight.start()
    watcher.start()

    finished_at = None
    gap_since = None
    try:
        while rclpy.ok():
            rclpy.spin_once(link, timeout_sec=0.05)
            rclpy.spin_once(ctrl, timeout_sec=0.0)
            if link.last_px4_rx:   # PX4 data watchdog (link PC <-> agent on this Pi)
                silent = time.time() - link.last_px4_rx
                if silent > PX4_GAP_WARN_S and gap_since is None:
                    gap_since = link.last_px4_rx
                    log(f"⚠️  No data from PX4 for {silent:.0f}s (Wi-Fi gap or Pi CPU overloaded?)")
                elif silent <= PX4_GAP_WARN_S and gap_since is not None:
                    log(f"📶 PX4 data back after a {link.last_px4_rx - gap_since:.0f}s gap")
                    gap_since = None
            if not flight.is_alive():
                finished_at = finished_at or time.time()
                sending = link.map_sender.pending() if link.map_sender else 0
                if time.time() - finished_at >= args.linger and (not sending or time.time() - finished_at > 90):
                    break
    except KeyboardInterrupt:
        log("🛑 Ctrl+C — landing first (Ctrl+C again to quit immediately)")
        mission.stop.set()
        try:
            end = time.time() + 70.0
            while flight.is_alive() and time.time() < end:
                rclpy.spin_once(link, timeout_sec=0.05)
                rclpy.spin_once(ctrl, timeout_sec=0.0)
        except KeyboardInterrupt:
            pass
    finally:
        watcher.stop_event.set()
        link.publish_state()
        for node in (link, ctrl):
            try:
                node.destroy_node()
            except Exception:
                pass
        if rclpy.ok():
            rclpy.shutdown()
    log(f"Done. Final status: {link.status}")
    log(f"📷 Camera frames received: {link.frame_count} | YOLO ran on {watcher.frames} frame(s), "
        f"{watcher.hits_total} with a box | box found by: {(link.box_found or {}).get('finder', 'nobody')}")
    if getattr(mission, "map_capture", None) is not None:
        log(f"🗺️  {mission.map_capture.summary()}")
    log(f"📁 Pictures: {capture_dir}   (view them: bash show_captures.sh)")
    return 0 if link.status in ("landed", "done_on_ground") else 1


if __name__ == "__main__":
    sys.exit(main())
