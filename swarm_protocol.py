"""Topic names, QoS and message helpers shared by the PC and the Raspberry Pi.

Keep this file IDENTICAL in:
    Remain_five_drone/swarm_protocol.py   (PC / WSL)
    Rasberry_pi_code/swarm_protocol.py    (Raspberry Pi)

Every message is a std_msgs/String holding compact JSON, except the camera
feed, which is sensor_msgs/CompressedImage (JPEG).

Frames
------
Gazebo world  : x = east, y = north (metres), origin at the world centre.
PX4 local NED : x = north, y = east, z = down, origin at each drone's spawn.
So for a drone spawned at (spawn_x, spawn_y):
    north = y_world - spawn_y          east = x_world - spawn_x
"""

from __future__ import annotations

import json
import time
from typing import Any, Optional

from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

# ── Topics ────────────────────────────────────────────────────────────────
ASSIGNMENT_TOPIC = "/swarm/assignment"   # PC -> Pi : survey plan (latched)
COMMAND_TOPIC = "/swarm/command"         # PC -> Pi : start / rtb / land (latched)
BOX_FOUND_TOPIC = "/swarm/box_found"     # both ways: first YOLO hit recalls fleet (latched)
MAP_SHOT_TOPIC = "/swarm/map_shot"       # Pi -> PC (via pi_link_bridge): area-map picture + pose


def swarm_state_topic(index: int) -> str:
    """Same topic the original coordinator uses: /px4_<i>/swarm_state."""
    return f"/px4_{int(index)}/swarm_state"


def camera_topic(index: int) -> str:
    """PC camera_relay.py -> Pi: JPEG frames of drone <i>'s down camera."""
    return f"/px4_{int(index)}/camera/image/compressed"


def drone_name(index: int) -> str:
    """Name used inside swarm_state messages (drone0 .. drone5)."""
    return f"drone{int(index)}"


# ── QoS ───────────────────────────────────────────────────────────────────
# Late joiners still receive the last plan / command / box alert.
LATCHED_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)
# Must match the original coordinator's /px4_<i>/swarm_state QoS.
STATE_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=10,
)
# Camera: drop old frames instead of queueing them over Wi-Fi.
CAMERA_QOS = QoSProfile(
    reliability=ReliabilityPolicy.BEST_EFFORT,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)

# Area-map pictures: every one must arrive (the bridge acks them, the Pi resends).
MAP_SHOT_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    history=HistoryPolicy.KEEP_LAST,
    depth=200,
)

# ── Statuses the Pi drone reports in swarm_state["status"] ────────────────
# transit = flying to its own patch, on_station = hovering at the patch start until
# every drone is there; then the PC sends the "survey" command and all start together.
FLYING_STATUSES = {"takeoff", "transit", "on_station", "survey", "rtb", "landing"}
STATION_STATUSES = {"on_station", "survey"}
FINISHED_STATUSES = {"landed", "done_on_ground", "failed"}


# ── JSON helpers ──────────────────────────────────────────────────────────
def encode(payload: dict) -> str:
    return json.dumps(payload, separators=(",", ":"))


def decode(text: str) -> Optional[dict]:
    try:
        data = json.loads(text)
    except (TypeError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def command(cmd: str, target: str = "all", **extra: Any) -> dict:
    """cmd is one of: start (take off in your slot and fly to your patch),
    survey (all drones are on their patches: start the survey rows now),
    rtb (return to base + land), land (land in place)."""
    return {"cmd": cmd, "target": target, "time": time.time(), **extra}


def command_targets(msg: dict, name: str) -> bool:
    target = str(msg.get("target", "all"))
    return target in ("all", name)


# ── Frames ────────────────────────────────────────────────────────────────
def local_to_world(spawn_x: float, spawn_y: float, north: float, east: float) -> tuple[float, float]:
    """PX4 local NED (north, east) -> Gazebo world (x_east, y_north)."""
    return float(spawn_x) + float(east), float(spawn_y) + float(north)


def world_to_local(spawn_x: float, spawn_y: float, x_east: float, y_north: float) -> tuple[float, float]:
    """Gazebo world (x_east, y_north) -> PX4 local NED (north, east)."""
    return float(y_north) - float(spawn_y), float(x_east) - float(spawn_x)


# ── Plan helpers (same layout as px4_gazebo_sim/mission/survey_launch.json) ─
def strip_plan_for_drones(plan: dict) -> dict:
    """What the PC publishes: the survey plan without the hidden box pose."""
    return {k: v for k, v in plan.items() if k not in ("target_box", "assignment_plot", "assignment_report")}


def plan_for_drone(plan: dict, index: int) -> Optional[dict]:
    """Pick drone <index>'s patch, spawn and altitude out of a survey plan."""
    patches = plan.get("patches") or []
    spawns = plan.get("spawns") or []
    if index >= len(patches) or index >= len(spawns):
        return None
    patch = patches[index]
    spawn = spawns[index]
    points = patch.get("waypoints_m") or []
    if not points:
        return None
    return {
        "area": plan.get("area"),
        "altitude_m": float(plan.get("altitude_m") or 9.0),
        "drone_id": patch.get("drone_id"),
        "patch_id": int(patch.get("id", index + 1)),
        "first_row": patch.get("first_row"),
        "last_row": patch.get("last_row"),
        "spawn_x": float(spawn["x"]),
        "spawn_y": float(spawn["y"]),
        "waypoints_world": [(float(p[0]), float(p[1])) for p in points],
        # area-map survey (mission "area_map"): rows + picture settings; "box" = box search
        "mission": plan.get("mission", "box"),
        "map": plan.get("map"),
        "pad_top": float(patch.get("pad_top", 0.0) or 0.0),
    }


def whole_in_frame(hits, width: int = 640, height: int = 480, margin: int = 3) -> list:
    """Keep only detections fully inside the picture.

    A hit cut by the image border is usually a tree/field edge sliver (false box). A real
    box is seen whole one frame later, so dropping edge hits costs nothing.
    """
    keep = []
    for hit in hits or []:
        box = hit.get("bbox") if isinstance(hit, dict) else None
        if not box or len(box) != 4:
            keep.append(hit)
            continue
        x1, y1, x2, y2 = (float(v) for v in box)
        if x1 > margin and y1 > margin and x2 < width - margin and y2 < height - margin:
            keep.append(hit)
    return keep
