# Robot External Hardware Interface Contract (`six_dof_arm`)

This document specifies the decoupled UDP + ROS 2 interface exposed by this playground when `enable_external_sdk:=true` (or via `external_sdk.launch.py`). External teleoperation applications (e.g., Mecka) connect to this interface like a commercial robot Ethernet SDK (Franka FCI / UR RTDE).

---

## 1. Robot Model & Coordinate Frames

- **Robot Name:** `six_dof_arm`
- **URDF (Xacro):** [`src/arm_description/urdf/six_dof_arm.urdf.xacro`](src/arm_description/urdf/six_dof_arm.urdf.xacro)
- **SRDF:** None (no MoveIt SRDF in this repository)
- **Base Link:** `base_link` (in Gazebo mode `use_gazebo:=true`, `world_to_base` fixed joint places `base_link` at `xyz="0 0 0.78"`, `rpy="0 0 0"` in `world`)
- **End-Effector Link:** `ee_link` (fixed to `link6` at `xyz="0.08 0 0"`, `rpy="0 0 0"`)
- **Wrist Camera Link:** `wrist_cam_link` (fixed to `link6` at `xyz="0.04 0.0 0.05"`, `rpy="0 0.3 0"`)

### Ordered Joint Specification (`N = 6`, All Revolute)

| Index | Joint Name | Parent → Child | Axis | `q_min` (rad) | `q_max` (rad) | `dq_max` (rad/s) | Effort Limit (Nm) | Initial `q` (rad) |
| :---: | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| 0 | `joint1` | `base_link` → `link1` | `0 0 1` | `-2.80` | `+2.80` | `2.0` | `100.0` | `0.00` |
| 1 | `joint2` | `link1` → `link2` | `0 1 0` | `-1.57` | `+1.57` | `2.0` | `100.0` | `0.25` |
| 2 | `joint3` | `link2` → `link3` | `0 1 0` | `-2.20` | `+2.20` | `2.5` | `80.0` | `-0.35` |
| 3 | `joint4` | `link3` → `link4` | `1 0 0` | `-2.80` | `+2.80` | `3.0` | `50.0` | `0.00` |
| 4 | `joint5` | `link4` → `link5` | `0 1 0` | `-2.00` | `+2.00` | `3.0` | `40.0` | `0.55` |
| 5 | `joint6` | `link5` → `link6` | `1 0 0` | `-3.14` | `+3.14` | `3.5` | `30.0` | `0.00` |

---

## 2. UDP Wire Protocol (`external_sdk_bridge`)

- **Dependency-Free C++17 Header:** [`src/external_sdk_bridge/include/playground_sdk_protocol.hpp`](src/external_sdk_bridge/include/playground_sdk_protocol.hpp) (zero ROS 2 or OS dependencies; copy or include directly).
- **Endianness:** Little-endian (`<` in Python `struct`).
- **UDP Ports (Loopback):**
  - **Command Intake (External App → Robot):** `127.0.0.1:9000` (configurable via `bind_ip`, `cmd_port`)
  - **State Streaming (Robot → External App):** `127.0.0.1:9001` (configurable via `state_dest_ip`, `state_port`)
- **Rates & Watchdog:**
  - **State Stream Rate:** `100 Hz` default (configurable `10.0–500.0 Hz` via `state_rate_hz`, matching `controller_manager` `100 Hz` update rate).
  - **Expected Command Rate:** `100 Hz` (or `>= 20 Hz`; must arrive within `500 ms`).
  - **Hardware-Level Watchdog:** If no valid command packet arrives for `500 ms` (`watchdog_timeout_ms:=500.0`) while active, `external_sdk_bridge` transitions `robot_mode` to `0 (IDLE)`, resets sequence tracking for clean reconnection, and holds the last valid joint position `hold_q`.
  - **Limit Guard:** Non-finite targets or targets outside `[q_min, q_max]` (`POSITION` mode) or `|dq| > dq_max` (`VELOCITY` mode) set `robot_mode = 2 (LIMIT_VIOLATION)` and preserve `hold_q`.

### `RobotStatePacket` (168 bytes, `#pragma pack(push, 1)`, Python `struct` `<IHBBQII6d6d6d`)

| Offset | Size | Type | Field | Notes |
| :---: | :---: | :--- | :--- | :--- |
| `0` | `4` | `uint32_t` | `magic` | `0x50475344` (`"PGSD"`) |
| `4` | `2` | `uint16_t` | `version` | `1` |
| `6` | `1` | `uint8_t` | `robot_mode` | `0 = IDLE`, `1 = EXTERNAL_CONTROL_ACTIVE`, `2 = LIMIT_VIOLATION` |
| `7` | `1` | `uint8_t` | `reserved` | `0` |
| `8` | `8` | `uint64_t` | `timestamp_ns` | `CLOCK_MONOTONIC` nanoseconds |
| `16` | `4` | `uint32_t` | `seq_num` | Monotonic state packet sequence |
| `20` | `4` | `uint32_t` | `reserved2` | `0` |
| `24` | `48` | `double[6]` | `q[6]` | Joint positions (rad), ordered `joint1..joint6` |
| `72` | `48` | `double[6]` | `dq[6]` | Joint velocities (rad/s) |
| `120` | `48` | `double[6]` | `tau[6]` | Joint efforts (Nm); `0.0` when hardware omits effort state interface |

### `RobotCommandPacket` (112 bytes, `#pragma pack(push, 1)`, Python `struct` `<IHBBII6d6d`)

| Offset | Size | Type | Field | Notes |
| :---: | :---: | :--- | :--- | :--- |
| `0` | `4` | `uint32_t` | `magic` | `0x50475344` (`"PGSD"`) |
| `4` | `2` | `uint16_t` | `version` | `1` |
| `6` | `1` | `uint8_t` | `cmd_mode` | `0 = HOLD`, `1 = POSITION`, `2 = VELOCITY` |
| `7` | `1` | `uint8_t` | `reserved` | `0` |
| `8` | `4` | `uint32_t` | `seq_num` | Strictly increasing per active session |
| `12` | `4` | `uint32_t` | `reserved2` | `0` |
| `16` | `48` | `double[6]` | `q_target[6]` | Target joint positions (rad), used when `cmd_mode == 1` |
| `64` | `48` | `double[6]` | `dq_target[6]` | Target joint velocities (rad/s), integrated when `cmd_mode == 2` |

---

## 3. ROS 2 Sensor & Visualization Topics

### Sensor Outputs (Sync & MCAP Recording)

| Topic | Type | Rate | Notes |
| :--- | :--- | :---: | :--- |
| `/joint_states` | `sensor_msgs/msg/JointState` | `100 Hz` | Published by `joint_state_broadcaster` with `header.stamp` |
| `/wrist_cam/image_raw` | `sensor_msgs/msg/Image` | `30 Hz` (sim) / `20 Hz` (Gazebo) | `640x480` `rgb8`, `frame_id: wrist_cam_link` |
| `/wrist_cam/camera_info` | `sensor_msgs/msg/CameraInfo` | `30 Hz` (sim) / `20 Hz` (Gazebo) | Matching `header.stamp` and `frame_id: wrist_cam_link` |
| `/ee_wrench` | `geometry_msgs/msg/WrenchStamped` | `50 Hz` (sim) / `100 Hz` (Gazebo) | Simulated or Gazebo F/T contact wrench in `ee_link` (also populates `tau[6]` via `/ee_contact/tau`) |
| `/ee_contact/markers` | `visualization_msgs/msg/MarkerArray` | `50 Hz` | RViz2 force arrow, contact halo ring, and Newtons readout (`Force Feedback`) |

### Passive RViz Visualization Hooks (`src/arm_description/rviz/six_dof_arm.rviz`)

| Topic | Type | RViz Display Name |
| :--- | :--- | :--- |
| `/external_teleop/workspace_bounds` | `visualization_msgs/msg/Marker` | `External Workspace Bounds` |
| `/external_teleop/target_pose` | `geometry_msgs/msg/PoseStamped` | `External Target Pose` |
| `/external_teleop/status_text` | `visualization_msgs/msg/Marker` | `External Status Text` |

---

## 4. Launch Commands & Smoke Test

### Standalone Playground Mode (Default, Unchanged)

```bash
# Lab 5 (ros2_control + internal teleop stack)
ros2 launch teleop_bringup lab5_ros2_control_rt.launch.py

# Gazebo Harmonic 3D physics + 20 Hz wrist camera + internal teleop stack
ros2 launch teleop_bringup sim_gazebo.launch.py
```

### External SDK Mode (`enable_external_sdk:=true`)

```bash
# Dedicated standalone entry point (ros2_control + external_sdk_bridge + 30 Hz camera)
ros2 launch teleop_bringup external_sdk.launch.py gui:=false
# Or via Makefile (add GUI=1 or WSLG=1 for RViz2):
make external-sdk

# Lab 5 with internal teleop disabled and external UDP bridge + 30 Hz camera enabled:
ros2 launch teleop_bringup lab5_ros2_control_rt.launch.py enable_external_sdk:=true

# Gazebo Harmonic with internal teleop disabled and external UDP bridge enabled:
ros2 launch teleop_bringup sim_gazebo.launch.py enable_external_sdk:=true
```

### Zero-ROS Smoke Test

```bash
python3 tools/test_external_sdk.py
```
