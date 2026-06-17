# ROS-Based Autonomous Shelf Inventory Inspection Robot

**Course:** TTTC2343 Robotics — UKM FTSM
**Group members:**
- Xuwei (A214014)
- Han Haozheng (A207411)
- Song Shihong (A207394)

## 1. Overview

A TIAGo mobile robot autonomously inspects shelves in a small warehouse.
It navigates to 6 shelf checkpoints, and at each shelf an on-board RGB
camera reads a QR code that encodes the shelf's live inventory data
(item type, count, status). A browser dashboard dispatches the robot and
displays both the expected status and the freshly-scanned inventory data
for each shelf.

## 2. Environment

- Ubuntu 20.04, ROS Noetic, Gazebo 11
- TIAGo robot — PAL Robotics public packages, source-built in
  `~/tiago_public_ws`
- AWS RoboMaker small warehouse world package

System packages: `libzbar0`
Python packages: `pyzbar`, `opencv-python`, `qrcode`, `pillow`
(`cv_bridge` ships with ROS Noetic)

This is a catkin package in `~/inventory_ws/src/`, built as an overlay on
`~/tiago_public_ws`.

## 3. Modifications made to ~/tiago_public_ws

Modified to run on a CPU-only / slow simulation. Originals backed up as
`*.bak`:
1. `sick_tim571_laser.gazebo.xacro` — laser switched from GPU ray to CPU
   ray.
2. `move_base.yaml` — higher planner/controller patience and lower
   controller frequency, to tolerate a low real-time-factor simulation.
3. `local_planner.yaml` (DWA) — reduced trajectory sampling for lower
   CPU load.
4. `global_costmap_public_sim.yaml` / `local_costmap_public_sim.yaml` —
   `inflation_radius` reduced from 0.55 to 0.30 m.

## 4. How to run

Build and source the workspace, then open 3 terminals:

Terminal 1 — warehouse world + TIAGo + QR signs:
    roslaunch inventory_inspection tiago_warehouse.launch gui:=false
After the world loads, tuck the arm (required — the costmap only models
the 0.275 m base):
    rosrun play_motion run_motion home

Terminal 2 — navigation + QR scanner:
    roslaunch inventory_inspection tiago_navigation.launch

Terminal 3 — web dashboard:
    roslaunch inventory_inspection web_ui.launch

Open http://localhost:8080 and click a shelf card to send the robot
there. When the robot reaches a shelf, the on-board camera reads the QR
and the card updates with a green "✓ Scanned" panel showing the live
inventory data.

## 5. Week 10 — Task action: QR code scanning

Each of the 6 shelves has a QR code attached to its west narrow face at
1.2 m height. The QR encodes a JSON payload with the shelf's actual
inventory state, for example:

    {"shelf":"shelf_03","status":"WRONG_ITEM","item":"Books",
     "count":15,"note":"Should be Toys"}

Pipeline:
1. `scripts/qr_scanner.py` subscribes to `/xtion/rgb/image_raw`, decodes
   QR codes with `pyzbar` at 2 Hz, and publishes the decoded JSON string
   on `/inspection/qr_detected` (`std_msgs/String`).
2. The web dashboard subscribes to that topic, parses the JSON, locates
   the matching shelf card by `.shelf`, and renders a "✓ Scanned" panel
   with status / item / count, with a color-coded status pill (OK =
   green, WRONG_ITEM = orange, EMPTY = red).
3. The expected status (pre-scripted) and scanned status (live, from the
   QR) are displayed side by side, so any discrepancy is visible.

To regenerate the QR PNGs from JSON definitions:
    python3 scripts/generate_qr_codes.py

## 6. Package structure

    launch/   tiago_warehouse.launch   — warehouse world + TIAGo + QR signs
              tiago_navigation.launch  — map server, localization, move_base,
                                         qr_scanner
              web_ui.launch            — rosbridge + web server
    config/   shelf_waypoints.yaml     — 6 shelf inspection checkpoints
    maps/     tiago_warehouse_map.*    — occupancy map used for navigation
    models/   qr_signs/                — 6 QR sign SDF models + material
                                         scripts + texture PNGs
    scripts/  gt_localization.py       — ground-truth localization (map->odom)
              qr_scanner.py            — pyzbar-based QR decoder node
              generate_qr_codes.py     — regenerates the 6 QR PNGs
              serve_web.py             — HTTP server for the dashboard
    web/      index.html, app.js,      — dashboard frontend
              style.css

## 7. Notes

- Localization uses a ground-truth node instead of AMCL — stable on a
  slow simulation.
- The 6 shelf waypoints are placed in the west aisle (x = 1.875 m), each
  facing east toward its shelf's narrow west face, with enough clearance
  for the robot footprint to stay outside the costmap inflation.
- All 6 QR signs are placed identically on the west narrow face of each
  shelf for consistency; the robot performs a clean south-to-north or
  north-to-south sweep along the west aisle to inspect all shelves.
