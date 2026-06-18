# Usage Guide — Intelligent Robot System

## Prerequisites

- Ubuntu 20.04, ROS Noetic, Gazebo 11
- TIAGo packages built in `~/tiago_public_ws`
- This package built in `~/inventory_ws` as an overlay
- System package: `libzbar0`
- Python packages: `pyzbar`, `opencv-python`, `qrcode`, `pillow`

Build and source the workspace:

    cd ~/inventory_ws && catkin_make
    source ~/inventory_ws/devel/setup.bash

## Running the system

### 0. (Optional) Clean up any stale processes

    pkill -9 -f 'gazebo|gzserver|gzclient|roslaunch|rosmaster|rviz|rosbridge|serve_web|amcl|move_base|slam_gmapping|qr_scanner|rqt_image'
    sleep 2

### Terminal 1 — Warehouse world + TIAGo + QR signs

    roslaunch inventory_inspection tiago_warehouse.launch gui:=true

Wait for Gazebo to finish loading, then tuck the arm (required — the
costmap only models the 0.275 m base; an untucked arm clips shelves):

    rosrun play_motion run_motion home

### Terminal 2 — Navigation + QR scanner

    roslaunch inventory_inspection tiago_navigation.launch

### Terminal 3 — Web dashboard

    roslaunch inventory_inspection web_ui.launch

Open <http://localhost:8080> and click a shelf card to send the robot
there. When it arrives, the on-board camera reads the QR code and the
card updates with a green "Scanned" panel showing the live inventory.

## Notes

- `gui:=true` shows the Gazebo 3D view; use `gui:=false` for faster
  simulation on low-end hardware.
- The arm must be tucked (`run_motion home`) before navigation, or it
  will clip the shelves during motion.
- TIAGo's laser is published on `/scan_raw`; the navigation launch relays
  it to `/scan`.
- Clicking another shelf mid-route preempts the current goal and
  redirects the robot.
