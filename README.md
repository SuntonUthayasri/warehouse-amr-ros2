# Warehouse Pallet Picking AMR (`my_bot`)

A ROS 2 Jazzy and Gazebo Harmonic simulation where a differential-drive robot locates color-coded pallets inside a warehouse, verifies their 8x8 binary ID tags using OpenCV, and docks in front of the requested pallet.

## How It Works

Instead of driving to fixed X/Y coordinates, the robot finds its target visually:

1. **Order Topic (`/warehouse/order`):** Send a pallet color (`PURPLE`, `GREEN`, or `BLUE`) over a ROS 2 topic.
2. **Search & Detection (`warehouse_inspector.py`):** The robot rotates in place, filters the RGB camera feed in HSV color space to spot the matching pallet, and warps the perspective of the marker mounted on the pallet to decode its 8x8 binary tag (`Tag #0`, `Tag #1`, or `Tag #2`).
3. **Visual Docking:** Once the color and tag ID match the active order, a finite state machine (`IDLE` → `SEARCHING` → `DOCKING` → `PICKING` → `DOCKED`) steers the robot (`/cmd_vel`) until it stops directly in front of the pallet. Sending a new order triggers a short `BACKING_UP` maneuver before searching for the next pallet.

## Project Layout

```text
src/my_bot/
├── config/
│   └── gz_bridge.yaml            # Bridges camera, cmd_vel, odometry, and clock between Gazebo and ROS 2
├── description/
│   └── robot_core.xacro          # Differential-drive chassis and front RGB camera URDF
├── launch/
│   └── launch_sim.launch.py      # Launches Gazebo Harmonic Depot world and spawns my_bot
├── scripts/
│   └── warehouse_inspector.py    # OpenCV HSV + 8x8 tag decoder and docking state machine
└── worlds/
    ├── warehouse.sdf             # OpenRobotics Depot world with 3 tagged pallets
    └── textures/                 # Binary marker textures (tag_0.png, tag_1.png, tag_2.png)
```

## Setup, Build & Run

Requires **Ubuntu 24.04**, **ROS 2 Jazzy**, **Gazebo Harmonic**, and **OpenCV** (`python3-opencv`, `ros-jazzy-cv-bridge`).

```bash
# 1. Clone and build the workspace
mkdir -p ~/amr_ws && cd ~/amr_ws
git clone https://github.com/SuntonUthayasri/warehouse-amr-ros2.git .
colcon build --symlink-install --packages-select my_bot
source install/setup.bash

# 2. Terminal 1 — Start Gazebo and spawn the robot
ros2 launch my_bot launch_sim.launch.py

# 3. Terminal 2 — Run the vision and docking node
ros2 run my_bot warehouse_inspector.py --ros-args -p use_sim_time:=true

# 4. Terminal 3 — Send a pallet order (PURPLE, GREEN, BLUE, or STOP)
ros2 topic pub --once /warehouse/order std_msgs/msg/String "{data: 'PURPLE'}"
```

Optional Camera Debug View: Open rviz2, set Fixed Frame to odom, add an Image display subscribed to /camera/debug_image, and set Reliability Policy to Best Effort.
