# Raspberry Pi side — fly drone 0 of the 6-drone swarm

This code runs on a Raspberry Pi and flies drone 0. The PC runs Gazebo, all six
PX4 SITL drones and drones 1-5. The Pi talks to PX4 drone 0 over uXRCE-DDS, the
same way a companion computer talks to a Pixhawk. It also runs the box YOLO model
on drone 0's camera.

```
PC (WSL)                                          Raspberry Pi
 Gazebo + 6 PX4  --XRCE relay 8888-------------->  MicroXRCEAgent -> pi_drone_node.py
 pi_link_bridge  --UDP 8990: plan, START,      -->  (flies drone 0, runs YOLO,
                   camera, box alert, positions     saves every YOLO frame)
                 <--UDP 8990: Pi status, box alert --
```

The UDP link works with WSL in its default NAT mode. You don't need to change
any network settings.

## What happens in a flight

1. The PC sends the plan. The Pi answers `ready` when PX4 and the plan are both OK.
2. The PC waits for the Pi, then sends **one START**. The Pi drone takes off
   first; the PC drones follow, counted from the Pi's real take-off (drone1 +3 s,
   ... drone5 +15 s). Each leaves 2 s after take-off, flies to the **start of its
   own patch** and hovers there.
3. When **all 6** are on their patches, the PC sends **GO**: all drones start
   their survey rows **together and at the same speed, 3 m/s** (Pi `--survey-speed`,
   PC `POLLINATION_SURVEY_SPEED`), slow enough for sharp YOLO pictures. YOLO
   looks for the box only in this phase.
   The Pi runs YOLO on drone 0's camera and saves every checked frame.
4. When **any** drone sees the box, it tells the others, and **all 6 return to
   base and land**. A YOLO hit cut by the picture border is ignored (tree/field
   edge); the real box is seen whole a frame later.

**If the Wi-Fi link stalls:** PX4 keeps hovering on the last setpoint. The Pi logs
`No data from PX4 ...` / `PX4 data back ...` and the PC relay logs
`nothing from the Pi agent ...`. After a stall the row continues where it stopped
(nothing is skipped). If the Pi drone does not get closer to home for 20 s after
the box is found, the PC switches PX4 itself to **RTL** (it flies home and lands).
`run_pi.sh` turns Wi-Fi power-save off (the usual cause of such stalls) or tells you
the command: `sudo apt-get install -y iw` (once), then `sudo iw dev wlan0 set power_save off`.
The PC also turns PX4's XRCE clock sync off for the Pi drone (`UXRCE_DDS_SYNCT=0`):
that sync needs replies under 10 ms, which Wi-Fi often can't give, and then the Pi
drone never connects (PC relay shows equal PX4->Pi and Pi->PX4 counts).

## Files

| File | Purpose |
|---|---|
| `install_pi.sh` | **Fresh Pi → ready** in one go: system update, swap, ROS 2, Agent, px4_msgs, YOLO. |
| `install_steps/` | The same install split into 9 steps, each ending with ✅ SUCCESSFUL / ❌ NOT SUCCESSFUL (see `install_steps/INSTALL-STEPS.txt`). |
| `run_pi.sh` | Starts `MicroXRCEAgent udp4 -p 8888` (if needed) and the drone node. |
| `pi_drone_node.py` | Flies drone 0: waits for PX4 + plan + START, takes off, flies to its patch, hovers until GO, flies its rows, returns, lands. Runs YOLO and shares box alerts. |
| `show_captures.sh` | Summary of the pictures + a web page to see them from the PC. |
| `pi_map_capture.py` | AREA MAP mission: level pictures along the rows, each matched to the drone pose at the frame's render time (clock offset to the PC measured over the link), saved here and sent to the PC for the field mosaic. |
| `swarm_udp.py` | The PC ↔ Pi UDP link (identical copy on the PC). |
| `swarm_protocol.py` | Topic names / QoS / frames (identical copy on the PC). |
| `check_link.sh` | Link test: PX4 topics, data, swarm topics, camera. |
| `drone_controller.py`, `ros_thread_spin.py`, `gz_compat.py`, `box_detector.py` | Flight control and YOLO helpers. |
| `models/box_yolo/best.pt` | Trained box YOLO weights. |
| `ros2_ws_src/px4_msgs/` | The PC's `px4_msgs` (must match the PX4 build). |

## 1. OS

Raspberry Pi 4 (4 GB+): **Ubuntu Server 22.04 LTS (64-bit)**, ROS 2 Humble.
In Raspberry Pi Imager's settings, set the hostname, user and Wi-Fi, and **enable SSH**.

## 2. Get the code

```bash
sudo apt-get update && sudo apt-get install -y git
cd ~
git clone https://github.com/AbdurRouf230/rasberrypi_deployment_repo.git
cd ~/rasberrypi_deployment_repo
```

**Update later** (new code from the repo):

```bash
cd ~/rasberrypi_deployment_repo && git pull
```

## 3. Install (once per SD card)

```bash
bash install_pi.sh            # everything, 1-2 hours
# or step by step with a SUCCESSFUL flag after each step:
cd install_steps && cat INSTALL-STEPS.txt
```

## 4. Fly

**Pi** (start it before or after the PC; it waits):

```bash
cd ~/rasberrypi_deployment_repo
bash run_pi.sh --drone 0
```

**PC** (WSL):

```bash
cd "/mnt/e/Multi Drone/POC/Rasberry_pi_test/Remain_five_drone"
source /opt/ros/humble/setup.bash && source ~/ros2_ws/install/setup.bash
python3 run_five_plus_pi.py --px4-dir ~/PX4-Main/PX4-Autopilot --reuse-plan --num-drones 6 \
    --pi-ip <PI_IP> --pi-port 8888 --box-in-drone 0
```

`--box-in-drone 0` puts the box on drone 0's rows: the Pi's YOLO must find it and
recall everyone. Leave it out to keep the box at a random place.

Expected on the Pi:

```
🔗 PC link connected from ...
📋 Plan received from PC: area pent_house rows 1-2
✅ Ready. Waiting for START from the PC (all drones take off in order)
▶️  PC says START (my take-off slot: +0s)
➡️  Flying to my patch: waypoint 1/4 ...
📍 On my patch — hovering until all drones are on theirs (PC sends GO)
🚦 PC says GO: all drones are on their patches — survey starts together
🔎 Survey: 3 more waypoint(s) at 3 m/s, YOLO on
🧠 YOLO frame 10: 0 hit(s) in 900 ms (saved in yolo_frames/)
📦 BOX DETECTED on the Pi (conf 0.87) — /swarm/box_found sent, returning to base
✅ On the ground
📷 Camera frames received: 412 | YOLO ran on 95 frame(s), 3 with a box | box found by: drone0
```

Expected on the PC: `🍓 Raspberry Pi drone is ready — starting all drones`,
`🚦 Synchronized start: drone0 +0s, drone1 +3s, ...`,
`📍 On their patches: drone0(Pi) ✓, drone1 transit, ...`,
`🚦 All drones on their patches (...) — SURVEY STARTS NOW for all drones together`,
`📦 Box found by the Raspberry Pi (drone0) — recalling all drones`.

Options for `run_pi.sh`: `--start auto` (don't wait for START), `--no-detect`,
`--detect-period 1`, `--save-frames 5` (save every 5th frame), `--altitude 12`,
`--link-port 8990`, `--station-timeout 300` (max hover on the patch waiting for GO),
`--survey-speed 3` (m/s along the rows), `--yolo-threads 3` (YOLO runs at low
priority on all cores but one, so the PX4 link always gets CPU).
Ctrl+C lands the drone first (press Ctrl+C twice to quit at once).

**AREA MAP mission** (photograph the whole area, no box): same command on the Pi,
`bash run_pi.sh --drone 0`. The PC decides the mission: there run
`python3 run_area_map.py --px4-dir ~/PX4-Main/PX4-Autopilot --pi-ip <Pi IP>`.
The Pi then prints `📋 Plan received from PC: AREA MAP ...`, flies its rows at 3 m/s
(YOLO off), saves `captures/<run>/drone1/map_*.jpg` + `map_images.jsonl` and sends every
picture to the PC (`🗺️ 86 map pictures (86 received by the PC, 0 lost) ...`); the PC
stitches all 6 drones into `Remain_five_drone/captures/<run>/mosaic/field_mosaic.png`.

## 5. See the pictures the Pi took

```bash
bash show_captures.sh
```

It prints a summary of the latest flight and starts a small web page. Open the
address it prints (for example `http://192.168.0.171:8000/`) in the PC's browser
and click through `drone1/yolo_frames/`:

- `frame_0001_nohit.jpg` … are the frames YOLO checked.
- `frame_0042_HIT.jpg` has a green box around the box YOLO found.
- `yolo_hit_<time>_bbox.png` is the frame that recalled the swarm.
- `yolo_log.csv` has one line per YOLO run: time, hits, confidence, ms, position.

Other options:
- Summary only: `bash show_captures.sh --list`
- Copy everything to the PC (PowerShell): `scp -r pi@<PI_IP>:~/rasberrypi_deployment_repo/captures .`

## Troubleshooting

| Symptom | Fix |
|---|---|
| PC: `Pi link: ... NOTHING received from the Pi` | `run_pi.sh` not running, wrong `--pi-ip`, or the Pi's firewall: `sudo ufw allow 8990/udp` |
| PC waits `for the Raspberry Pi drone to be ready` | On the Pi: `bash run_pi.sh --drone 0`; check that it prints `PX4 /px4_0 connected` and `Plan received` |
| Pi: `Waiting for PX4 on /px4_0/fmu/out/...` forever | PC must run with `--pi-ip <this Pi>`; same `--pi-port` as `AGENT_PORT` (8888); see `/tmp/xrce_agent_8888.log` |
| Pi: `No camera frames` | PC camera relay not running (don't use `--no-camera-relay`), or the link is down (see the first row) |
| Pi: `Still waiting for START` | The PC is still starting, or an old PC version without `pi_link_bridge.py` |
| `installed files are damaged`, `UnicodeDecodeError`, `Segmentation fault` | SD card is corrupting data: use a good SanDisk/Samsung card and reinstall |
| Pi drone hovers mid-row, `No data from PX4 for ...s` | Wi-Fi stall: `sudo iw dev wlan0 set power_save off`, keep the Pi close to the router (or use a cable). It continues by itself when the link is back |
| A build stops with `Killed` | Out of memory: `JOBS=1 bash install_pi.sh` |
| `libGL.so.1: cannot open shared object file` | `sudo apt-get install -y libgl1 libglib2.0-0` |
