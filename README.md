# F1TENTH Autonomous Racing Simulation Platform (3D Webots + 2D ROS 2 Jazzy)

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Webots R2025a](https://img.shields.io/badge/Webots-R2025a-00A8E8)](https://cyberbotics.com/)
[![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![C++](https://img.shields.io/badge/C%2B%2B-Modular%20Core-00599C?logo=cplusplus&logoColor=white)](https://isocpp.org/)

A unified, modular autonomous racing simulation platform combining **3D physics-based racing in Webots R2025a** with **2D high-speed simulation in F1TENTH Gym ROS 2** — all managed from a single workspace and unified launcher.

---

## Key Features

### 1. 3D Webots R2025a Simulation
- **Arak University of Technology (ArakUT) Grand Prix Circuit (`worlds/f1tenth_circuit.wbt`)**:
  - **1.55 km** flat technical circuit (`Z = 0.050 m`) with uniform **6.0 m** track width.
  - Sharp technical corners (Hairpin 1, Chicane, Hairpin 2), 3.0 m continuous safety barriers, pit building, multi-tier grandstands, TecPro runoff barriers, floodlight towers, and official ArakUT branding.
- **Red Bull Ring 3D Circuit (`worlds/redbull_ring.wbt`)**:
  - Full-scale 3D circuit generated from map contours (`generate_redbull_ring.py`).
- **BMW X5 Sensor & Control Suite (`controllers/f1tenth_controller/f1tenth_controller.py`)**:
  - **Velodyne Puck LiDAR** (1080 beams, 270° FOV, up to 30 m range) + **RGB Camera** (640×480) + **GPS**, **Gyro**, and **InertialUnit**.
  - **Real-time On-Screen Mini-Map HUD** (260×150 translucent overlay showing live vehicle position, heading, speed, and active mode).
  - **Safe `STANDBY` Startup**: Vehicle initializes parked with brakes locked (`0 km/h`).
  - **Multi-Mode Operation**:
    - `STANDBY`: Stationary safe idle.
    - `MANUAL`: Keyboard (`W/A/S/D` or Arrow keys) and Gamepad/Joystick support.
    - `AUTONOMOUS`: External control via ROS 2 Jazzy (`/drive` topic) bridged through `scripts/ros2_f1tenth_bridge.py`.
    - `PILOT`: Built-in autonomous racing mode combining a **6-state FSM**, **Disparity Extender Follow-The-Gap**, and **Camera road-centroid fusion**.

### 2. 2D F1TENTH Gym ROS 2 Simulation (`sim_2d/`)
- Integrated `f1tenth_gym_ros` colcon workspace with **RViz2** visualization.
- Supports **11 ready-to-use 2D tracks** across `maps/`, `tracks/`, and `sim_2d/src/f1tenth_gym_ros/maps/`:
  `redbull_ring`, `berlin`, `columbia`, `levine`, `levine_blocked`, `levine_lobby`, `mtl`, `porto`, `stata_basement`, `torino`, `Spielberg_map`.

### 3. Modular Core Algorithms & Processing Nodes
- **`core_algorithms/`**: Kinematic & dynamic single-track / Ackermann vehicle models (`kinematics/`), 2D LiDAR ray-casting & distance transform (`lidar_simulation/`), and shared communication channels (`common/`).
- **`processing_nodes/`**: Modular C++ nodes (`simulator_node.cpp`, `mux_node.cpp`, `behavior_controller_node.cpp`, `keyboard_teleop_node.cpp`, `random_walk_node.cpp`).

---

## Repository Structure

```text
F1-10/
├── run_simulation.sh              # Unified launcher for 3D Webots & 2D Gym ROS 2
├── CMakeLists.txt & package.xml   # C++ core package build configuration
├── generate_redbull_ring.py       # Red Bull Ring 3D world generator
│
├── controllers/
│   └── f1tenth_controller/        # Webots vehicle controller (FSM, Pilot, ROS 2 bridge, HUD)
├── worlds/                        # Webots 3D worlds (f1tenth_circuit.wbt, redbull_ring.wbt)
├── protos/                        # Custom Webots PROTO definitions (BmwX3.proto)
├── textures/                      # Generated circuit & branding textures
│
├── sim_2d/                        # Integrated 2D ROS 2 Jazzy colcon workspace
│   └── src/f1tenth_gym_ros/       # F1TENTH Gym ROS 2 bridge & RViz2 config
│
├── maps/                          # 2D map assets (redbull_ring.yaml / .png)
├── tracks/                        # 9 standard F1TENTH 2D tracks (berlin, levine, porto, ...)
├── scripts/                       # World/texture generators, ROS 2 bridge, and test suites
│   ├── generate_f1tenth_world.py
│   ├── generate_textures.py
│   ├── ros2_f1tenth_bridge.py
│   ├── test_controller_modes.py
│   ├── test_fsm.py
│   ├── test_bridge_tunnel_geometry.py
│   └── verify_fixes.py
│
├── core_algorithms/               # Kinematics, 2D LiDAR ray-casting & distance transform
├── processing_nodes/              # C++ simulation, mux, behavior, teleop & random-walk nodes
├── configs/ & launch/             # URDF/Xacro model, simulation params & RViz configs
└── docs/                          # Reference slides, diagrams & original documentation
```

---

## Prerequisites & Setup

- **OS**: Ubuntu 24.04 LTS
- **ROS 2**: ROS 2 Jazzy (`ackermann_msgs`, `nav2_map_server`, `nav2_lifecycle_manager`, `robot_state_publisher`, `rviz2`)
- **3D Simulator**: Webots R2025a
- **Python**: Python 3.12 with `numpy`, `scipy`, `opencv-python`, `pillow`, and `f110_gym`

### Build the 2D Simulator Workspace
```bash
source /opt/ros/jazzy/setup.bash
cd sim_2d
colcon build --symlink-install
source install/setup.bash
```

*(Optional)* Regenerate the 3D ArakUT world or textures:
```bash
python3 scripts/generate_textures.py
python3 scripts/generate_f1tenth_world.py
```

---

## Quick Start

All simulators and circuits are launched through `./run_simulation.sh`:

### 3D Webots Simulation
```bash
# ArakUT Grand Prix Circuit (default, parked in STANDBY + ROS 2 bridge)
./run_simulation.sh
# or explicitly:
./run_simulation.sh --3d

# Red Bull Ring 3D Circuit
./run_simulation.sh --redbull
```

### 2D F1TENTH Gym ROS 2 (RViz2)
```bash
# Default map (redbull_ring)
./run_simulation.sh --2d

# Specify any available 2D map
./run_simulation.sh --2d berlin
./run_simulation.sh --2d levine
./run_simulation.sh --2d porto
```

Run `./run_simulation.sh --help` to list all options and available 2D maps.

---

## In-Simulator Controls (Webots 3D)

| Input | Action |
| :--- | :--- |
| `M` | Cycle mode (`STANDBY` ↔ `MANUAL` ↔ `AUTONOMOUS`) |
| `1` / `2` / `3` | Direct mode select (`1`: STANDBY, `2`: MANUAL, `3`: AUTONOMOUS) |
| `W` / `Up` | Accelerate (auto-engages `MANUAL` mode) |
| `S` / `Down` | Brake / Reverse when stopped |
| `A` / `Left`, `D` / `Right` | Steer left / right (with smooth auto-centering) |
| `Space` | Emergency stop & lock brakes (`STANDBY`) |
| `P` | Toggle built-in AI `PILOT` mode |
| Gamepad / Joystick | Analog steering & throttle + button mode toggle |

---

## ROS 2 Interface

When running the Webots 3D simulator, `scripts/ros2_f1tenth_bridge.py` exposes standard ROS 2 Jazzy topics (matching `f1tenth_gym_ros` conventions):

| Topic | Message Type | Direction | Description |
| :--- | :--- | :--- | :--- |
| `/scan` | `sensor_msgs/msg/LaserScan` | Published | 1080-beam 2D LiDAR scan (270° FOV) |
| `/odom` | `nav_msgs/msg/Odometry` | Published | Vehicle position and linear velocity |
| `/drive` | `ackermann_msgs/msg/AckermannDriveStamped` | Subscribed | Target speed (m/s) and steering angle (rad) |

---

## Verification & Tests

Run the unit and integration test suites for the controller modes and deterministic FSM:

```bash
python3 scripts/test_fsm.py
python3 scripts/test_controller_modes.py
```
