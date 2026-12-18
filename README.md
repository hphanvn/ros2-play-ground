<div align="center">

# ROS 2 Teleop Playground

**A production-patterned 6-DoF Robotic Arm Teleoperation & Data-Capture System in ROS 2 Jazzy**

[![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy%20Jalisco-22314E?style=flat-square&logo=ros&logoColor=white)](https://docs.ros.org/en/jazzy/)
[![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic%203D%20Sim-FF6F00?style=flat-square&logo=gazebo&logoColor=white)](https://gazebosim.org/)
[![Ubuntu 24.04](https://img.shields.io/badge/Ubuntu-24.04%20LTS-E95420?style=flat-square&logo=ubuntu&logoColor=white)](https://ubuntu.com/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17%20%2B%20Eigen3-00599C?style=flat-square&logo=cplusplus&logoColor=white)](https://eigen.tuxfamily.org/)
[![Python 3](https://img.shields.io/badge/Python-3.12%20%2B%20pytest-3776AB?style=flat-square&logo=python&logoColor=white)](https://www.python.org/)
[![Docker](https://img.shields.io/badge/Docker-Headless%20%2B%20X11%20%2F%20WSLg-2496ED?style=flat-square&logo=docker&logoColor=white)](Dockerfile)
[![Build](https://img.shields.io/badge/colcon%20build--Wall%20--Wextra-0%20warnings-brightgreen?style=flat-square)](#verification--test-suite)
[![Tests](https://img.shields.io/badge/tests-34%2F34%20passing-brightgreen?style=flat-square)](#verification--test-suite)
[![License](https://img.shields.io/badge/License-Apache--2.0-blue?style=flat-square)](LICENSE)

*Built for C/C++ embedded and control engineers who want to master ROS 2 internals—from DDS QoS and Lifecycle state machines to `ros2_control`, lock-free 1 kHz real-time loops, intra-process zero-copy composition, MCAP capture, and full **3D Gazebo Harmonic physics & wrist-camera simulation**.*

</div>

---

## Engineering Highlights

| Pillar | What's Implemented |
| :--- | :--- |
| **Real-Time Loop Separation** | Dedicated **1 kHz** C++17 `std::thread` (`clock_nanosleep`, `SCHED_FIFO` hook, zero heap allocations) decoupled from DDS via wait-free, cache-line-padded **SPSC ring buffers**, publishing live p50/p95/p99 loop jitter. |
| **Industrial Safety Watchdog** | `rclcpp_lifecycle::LifecycleNode` (`unconfigured → inactive → active`) enforcing monotonic `seq` filtering, workspace bounding box, velocity/acceleration ramping, and link-loss `SAFE_STOP` with explicit re-clutch latch. |
| **Analytical DLS Kinematics** | **Eigen3** forward kinematics, 6×6 geometric Jacobian, and **Damped Least Squares ($\lambda$)** inverse velocity kinematics with joint-limit clamping and raw pseudo-inverse singularity comparison. |
| **ROS 2 Control & 3D Sim** | `ros2_control` `SystemInterface` plugin (`arm_hardware/SixDofArmHardware`) for fast headless/kinematic labs, **plus** `gz_ros2_control` + **Gazebo Harmonic** 3D physics (`teleop_arena.sdf`) & live `640x480` RGB wrist camera (`make sim`). |
| **Zero-Copy & MCAP Capture** | `rclcpp_components` container passing `std::unique_ptr<sensor_msgs::msg::Image>` with **verified TX == RX pointer equality**, `ApproximateTimeSynchronizer`, and **MCAP** recording + Python skew inspector. |
| **Zero-Headache Ergonomics** | Multi-package workspace builds cleanly with `colcon build --symlink-install` (`-Wall -Wextra`, **0 warnings**), runs headless by default or with RViz2 (`GUI=1` / `WSLG=1`), and ships **31 automated tests**. |

---

## System Architecture

```mermaid
flowchart LR
    OP["teleop_operator<br/>(Python, 50 Hz)"] -->|"/teleop/raw_cmd<br/>(TeleopCommand)"| FI["network_fault_injector<br/>(Latency, Jitter, Drop, Blackout)"]
    FI -->|"/teleop/cmd<br/>(BestEffort / Reliable)"| SC["safety_controller<br/>(Lifecycle + Watchdog + Action)"]

    SC -->|"/teleop/safe_cmd<br/>(TwistStamped)"| IK["cartesian_ik_node<br/>(Eigen3 DLS IK)"]
    SC -->|"/teleop/safe_cmd"| RT["rt_bridge_node<br/>(SPSC Ring <-> 1 kHz RT Thread)"]
    RT -->|"/rt_bridge/loop_metrics<br/>(p50/p95/p99 us)"| MON["Telemetry / CLI"]

    IK -->|"/forward_position_controller/commands"| CM["controller_manager<br/>(SixDofArmHardware HAL)"]
    CM -->|"/joint_states"| RSP["robot_state_publisher<br/>(6-DoF URDF + tf2)"]
    RSP -->|"/tf, /tf_static"| RVIZ["RViz2<br/>(Optional GUI)"]

    subgraph ZC["teleop_zero_copy_container (Intra-Process Zero-Copy)"]
        PROD["SensorProducerComponent"] -->|"std::unique_ptr<Image><br/>(TX == RX ptr)"| CONS["ZeroCopyConsumerComponent"]
    end

    PROD -->|"/wrist_cam/image_raw"| SYNC["time_sync_logger<br/>(ApproximateTimeSynchronizer)"]
    CM -->|"/joint_states"| SYNC
    SYNC -->|"/sync/skew_ms & MCAP"| BAG["ros2 bag -s mcap<br/>+ mcap_inspector"]
```

---

## Workspace Packages

| Package | Stack | Key Components |
| :--- | :--- | :--- |
| [`teleop_msgs`](src/teleop_msgs) | ROS 2 IDL | `TeleopCommand.msg`, `LoopMetrics.msg`, `SetTeleopMode.srv`, `MoveToHome.action` |
| | [`arm_description`](src/arm_description) | URDF / Xacro + SDF | 6-DoF manipulator (`base_link` → `link1..6` → `ee_link` + `wrist_cam_link`), `teleop_arena.sdf` 3D world, RViz2 layout |
| [`teleop_core`](src/teleop_core) | C++17 + Eigen3 | `qos_receiver_node`, `safety_controller_node`, `cartesian_ik_node`, `rt_bridge_node`, `teleop_zero_copy_components` |
| [`arm_hardware`](src/arm_hardware) | C++17 | `arm_hardware/SixDofArmHardware` (`SystemInterface` plugin), `MockVendorSdk`, `arm_controllers.yaml` |
| [`teleop_tools`](src/teleop_tools) | Python 3 | `teleop_operator`, `network_fault_injector`, `time_sync_logger`, `mcap_inspector` |
| [`teleop_bringup`](src/teleop_bringup) | Python Launch | `lab1_qos.launch.py` .. `lab6_full_stack.launch.py`, `safety_params.yaml`, `launch_testing` suites |

---

## Quickstart

Everything runs inside a reproducible **ROS 2 Jazzy** Docker container—no host ROS installation required.

```bash
# 1. Build the ROS 2 Jazzy image
make build-img

# 2. Build all 6 packages (--symlink-install, -Wall -Wextra, 0 warnings)
make build

# 3. Run the full 34-test suite (GoogleTest + pytest + launch_testing + Gazebo)
make test

# 4. Launch the 3D Gazebo Harmonic physics + wrist-camera showcase!
make sim WSLG=1   # Windows 11 WSL2 (use GUI=1 on Ubuntu X11, or omit for headless)
```

<details>
<summary><b>GUI Forwarding & DevContainer Options (Ubuntu X11, Windows 11 WSLg, VS Code, Headless)</b></summary>

All labs run **headless by default** (`HEADLESS=1`). To launch RViz2 in Labs 4–6:

- **Ubuntu Linux (X11):**
  ```bash
  xhost +local:docker
  make lab4 GUI=1
  # Or open a GUI-enabled interactive shell:
  make shell GUI=1
  ```
- **Windows 11 (WSL2 + WSLg):**
  ```bash
  make lab4 WSLG=1
  # If RViz2 hits a GPU/OpenGL driver issue inside Docker, enable software rendering:
  LIBGL_ALWAYS_SOFTWARE=1 make lab4 WSLG=1
  ```
- **VS Code DevContainer:**
  Open the repository in VS Code and select **Reopen in Container** ([`.devcontainer/devcontainer.json`](.devcontainer/devcontainer.json)).

</details>

---

## 6-Lab Hands-On Curriculum

Each lab in **[`LEARNING_GUIDE.md`](LEARNING_GUIDE.md)** takes 20–30 minutes and includes a plain-English mental model, ASCII architecture diagram, ROS 2 CLI inspection checklist, and a **"Break It & Fix It"** experiment:

| Lab | Command | Core ROS 2 Concepts | "Break It & Fix It" Experiment |
| :---: | :--- | :--- | :--- |
| **1** | `make lab1` | DDS Graph, Custom Interfaces, QoS | Compare `BestEffort` vs `Reliable` under 150 ms jitter & 15% loss; diagnose intentional RxO mismatch via `ros2 topic info -v` |
| **2** | `make lab2` | Live Parameters, Services, Actions | Test invalid param rejection, toggle clutch via `/teleop/set_mode`, and preempt/cancel `MoveToHome.action` mid-motion |
| **3** | `make lab3` | `LifecycleNode` & Safety Watchdog | Walk `configure → activate → deactivate`; inject a 500 ms blackout and verify `SAFE_STOP` latch until explicit re-clutch |
| **4** | `make lab4` | URDF, `tf2` & Cartesian DLS IK | Inspect `tf2_echo` & `view_frames`; drive into a singularity and compare raw pseudo-inverse (`lambda=0`) vs DLS (`lambda=0.05`) |
| **5** | `make lab5` | `ros2_control` HAL & 1 kHz RT Loop | Inspect `ros2 control list_controllers`; inject a blocking mutex + heap alloc (`inject_rt_fault`) and watch p99 jitter spike |
| **6** | `make lab6` | Zero-Copy, Time Sync & MCAP | Verify identical `TX == RX` pointer addresses, record to MCAP (`ros2 bag record -s mcap`), and audit skew with `mcap_inspector` |
| **7** | `make sim` | 3D Gazebo Harmonic + Camera | Full 3D rigid-body physics (`gz_ros2_control`), tabletop workcell, and live `640x480` rendered RGB wrist camera |

---

## Verification & Test Suite

`make test` executes **34 automated tests** across C++ unit, Python unit, and multi-node ROS 2 + Gazebo integration layers:

- **C++ GoogleTest (`teleop_core` — 12 tests):**
  - `test_safety_filter` (6 tests): monotonic `seq` filtering, watchdog timeout + re-clutch latch, operator clutch release/re-engage recovery, e-stop, workspace box, jitter percentiles.
  - `test_arm_kinematics` (4 tests): zero-pose FK verification, finite-difference Jacobian check, singularity DLS velocity bounding, joint-limit clamping.
  - `test_spsc_ring_buffer` (2 tests): FIFO wrap-around + 100,000-item concurrent SPSC stress test.
- **Python `pytest` (`teleop_tools` — 7 tests):**
  - `test_fault_engine.py` (5 tests): passthrough, seeded drops, latency/jitter bounds, packet reordering, timed blackouts.
  - `test_mcap_alignment.py` (2 tests): nearest-neighbor timestamp skew + full `rosbag2_py` MCAP write/inspect round-trip.
- **ROS 2 `launch_testing` (`teleop_bringup` — 4 end-to-end suites):**
  - `test_lab1_qos_pipeline.py`: live operator → fault injector → QoS receiver telemetry.
  - `test_lab2_lab3_safety_lifecycle.py`: lifecycle transitions, blackout watchdog trip, `/teleop/set_mode` recovery, action cancel & completion.
  - `test_lab5_lab6_control_and_sync.py`: `ros2_control` joint actuation, 1 kHz RT loop metrics, verified zero-copy `TX == RX` pointer equality, and `<50 ms` time-sync alignment.
  - `test_sim_gazebo.py`: headless **Gazebo Harmonic** physics `/clock` + `gz_ros2_control` 6-DoF joint actuation.

---

## Makefile Reference

`Makefile` auto-detects host vs. container execution and wraps commands transparently:

| Target | Description |
| :--- | :--- |
| `make build-img` | Build the `ros2_teleop_playground:jazzy` Docker image |
| `make shell` | Open an interactive container bash shell (`GUI=1` / `WSLG=1` optional) |
| `make build` | Build all packages with `colcon build --symlink-install` |
| `make test` | Run `colcon test` and print verbose results |
| `make clean` | Remove `build/`, `install/`, and `log/` |
| `make lab1` .. `make lab6` | Launch Lab 1 through Lab 6 (`GUI=1` / `WSLG=1` / `HEADLESS=1`) |
| `make sim` | Launch 3D Gazebo Harmonic physics + rendered wrist camera + RViz2 (`GUI=1` / `WSLG=1`) |
| `make tutorial` | Launch the unified zero-to-advanced Web Learning Studio (from `../rt-teleop/tutorial/`) |
| `make tutorial-cli` | Launch the live 8-mission CLI `--tutorial` HUD across both repositories |
