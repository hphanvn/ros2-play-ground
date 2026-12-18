# ROS 2 Teleop Playground — Hands-On Learning Guide

Six focused 20–30 minute labs taking you from DDS pub/sub fundamentals up to `ros2_control`, lock-free 1 kHz real-time loops, zero-copy intra-process composition, and MCAP episode capture.

> **Unified Zero-to-Advanced Tutorial Studio:** Want interactive algorithm visualizers, math derivations, and a guided 8-mission CLI walkthrough covering **both** `ros2-play-ground` and `rt-teleop`? Run `make tutorial` (Web Learning Studio, or open `../rt-teleop/tutorial/index.html`) or `make tutorial-cli WSLG=1` (live CLI HUD).

## How to Run Multi-Terminal Labs

Every container shares `ROS_DOMAIN_ID=42` (`network_mode: host`, `ipc: host`). For each lab:
- **Terminal 1 (Lab stack):** Run `make labN` (or `make labN GUI=1` / `make labN WSLG=1` for Labs 4–6 with RViz2).
- **Terminal 2 (ROS 2 CLI inspector):** Run `make shell` to open an interactive shell with `/opt/ros/jazzy/setup.bash` and `/ros2_ws/install/setup.bash` already sourced.

---

## Lab 1 — Graph, Custom Interfaces & DDS QoS

### Concept Overview
Unlike a single-process RTOS message queue, ROS 2 nodes communicate over **DDS** (Data Distribution Service) using decentralized peer-to-peer discovery. Every topic connection has a **QoS contract** (Reliability, Durability, History depth). For high-rate teleoperation, `BestEffort + Volatile + KeepLast(1)` drops stale packets rather than stalling on TCP-style retransmissions (head-of-line blocking).

```text
+-----------------+   /teleop/raw_cmd   +------------------------+   /teleop/cmd   +--------------+
| teleop_operator | ------------------> | network_fault_injector | --------------> | qos_receiver |
| (Python, 50 Hz) |   (TeleopCommand)   |  (latency/jitter/drop) |  (TeleopCommand)| (C++, stats) |
+-----------------+                     +------------------------+                 +--------------+
                                                                                          |
                                                                                          v /teleop/loop_metrics
                                                                                     (LoopMetrics)
```

### Run Command
```bash
make lab1
```

### ROS 2 CLI Inspection Checklist
In Terminal 2 (`make shell`):
```bash
ros2 node list
ros2 node info /qos_receiver

ros2 interface package teleop_msgs
ros2 interface show teleop_msgs/msg/TeleopCommand
ros2 interface show teleop_msgs/msg/LoopMetrics

ros2 topic hz /teleop/cmd
ros2 topic bw /teleop/cmd
ros2 topic delay /teleop/cmd
ros2 topic info -v /teleop/cmd
ros2 topic echo /teleop/loop_metrics
```

### "Break It & Fix It" Experiment
1. **Inject WAN jitter & packet loss live** (watch `dropped_packet_count` and `jitter_p99_us` climb on `/teleop/loop_metrics`):
   ```bash
   ros2 param set /network_fault_injector base_latency_ms 50.0
   ros2 param set /network_fault_injector jitter_ms 150.0
   ros2 param set /network_fault_injector drop_rate 0.15
   ```
2. **Compare `BestEffort` vs `Reliable` under loss** (stop Terminal 1 with `Ctrl+C` and relaunch):
   ```bash
   ros2 launch teleop_bringup lab1_qos.launch.py \
     pub_reliability:=reliable sub_reliability:=reliable \
     latency_ms:=50.0 jitter_ms:=150.0 drop_rate:=0.15
   ```
3. **Break DDS RxO (Request vs Offered) compatibility intentionally:**
   A `Reliable` subscriber **cannot** match a `BestEffort` publisher:
   ```bash
   ros2 launch teleop_bringup lab1_qos.launch.py \
     pub_reliability:=best_effort sub_reliability:=reliable
   ```
   Observe `qos_receiver` logging `Incompatible QoS on /teleop/cmd` and zero messages arriving. Diagnose it with:
   ```bash
   ros2 topic info -v /teleop/cmd
   ```
4. **Fix it:** Match `sub_reliability:=best_effort` (or upgrade publisher to `reliable`).

---

## Lab 2 — Parameters, Services & Actions

### Concept Overview
ROS 2 separates communication into three distinct patterns:
- **Topics:** Continuous, asynchronous data streams (`/teleop/safe_cmd`).
- **Parameters:** Live-tunable node configuration with validation callbacks (`max_linear_vel`, workspace bounds).
- **Services:** Short, synchronous request/response state transitions (`/teleop/set_mode` to toggle clutch, e-stop, or safety mode).
- **Actions:** Long-running, feedback-streaming, **preemptible/cancelable** tasks (`/teleop/move_to_home`).

```text
  /teleop/raw_cmd        /teleop/cmd       +-------------------+   /teleop/safe_cmd
teleop_operator ---> fault_injector -----> | safety_controller | ------------------->
                                           |   (C++17, 100Hz)  | ---> /joint_states
                     /teleop/set_mode  <== |                   |
                   /teleop/move_to_home <==>                   |
                                           +-------------------+
```

### Run Command
```bash
make lab2
```

### ROS 2 CLI Inspection Checklist
```bash
# Parameters
ros2 param list /safety_controller
ros2 param get /safety_controller max_linear_vel
ros2 param set /safety_controller max_linear_vel 0.15
ros2 param set /safety_controller workspace_max_x 0.55

# Services
ros2 service list | grep teleop
ros2 interface show teleop_msgs/srv/SetTeleopMode
ros2 service call /teleop/set_mode teleop_msgs/srv/SetTeleopMode \
  "{set_clutch: true, clutch_enabled: true, safety_mode: 2}"

# Actions
ros2 action list
ros2 action info /teleop/move_to_home
ros2 action send_goal /teleop/move_to_home teleop_msgs/action/MoveToHome "{duration_sec: 4.0}" --feedback
```

### "Break It & Fix It" Experiment
1. **Test parameter validation:** Try setting a physically invalid negative velocity limit:
   ```bash
   ros2 param set /safety_controller max_linear_vel -1.0
   ```
   The `on_parameters_changed` callback rejects it (`max_linear_vel must be > 0`) without corrupting the controller.
2. **Disable the dead-man clutch:**
   ```bash
   ros2 service call /teleop/set_mode teleop_msgs/srv/SetTeleopMode \
     "{set_clutch: true, clutch_enabled: false}"
   ```
   Watch `/teleop/safe_cmd` ramp smoothly to zero (`ros2 topic echo /teleop/safe_cmd`). Re-enable with `clutch_enabled: true`.
3. **Cancel an Action mid-motion:**
   Run a 6-second homing goal with live feedback, then press `Ctrl+C` after ~2 seconds:
   ```bash
   ros2 action send_goal /teleop/move_to_home teleop_msgs/action/MoveToHome "{duration_sec: 6.0}" --feedback
   ```
   Observe `safety_controller` logging `MoveToHome cancellation requested` and halting homing cleanly. Then send `{duration_sec: 1.5}` and let it succeed (`final_max_joint_error_rad: 0.0`).

---

## Lab 3 — Lifecycle Nodes & Teleop Safety Watchdog

### Concept Overview
Standard nodes start publishing as soon as their constructor finishes—dangerous for hardware. `rclcpp_lifecycle::LifecycleNode` enforces an explicit state machine (`unconfigured` → `inactive` → `active` → `finalized`) using `LifecyclePublisher`s that suppress output until `on_activate()`. Inside the active loop, a **heartbeat watchdog** monitors `/teleop/cmd` freshness and latches `WATCHDOG_SAFE_STOP` on link loss until the operator explicitly re-clutches.

```text
  [unconfigured] --(configure)--> [inactive] --(activate)--> [active]
        ^                             |                         |
        +---------(cleanup)-----------+------(deactivate)-------+
```

### Run Command
```bash
make lab3
```
*(Note: `safety_controller` intentionally starts in `unconfigured`.)*

### ROS 2 CLI Inspection Checklist
```bash
ros2 lifecycle list /safety_controller
ros2 lifecycle get /safety_controller

ros2 lifecycle set /safety_controller configure
ros2 lifecycle set /safety_controller activate
ros2 topic echo /teleop/loop_metrics
```

### "Break It & Fix It" Experiment
1. **Trigger a 500 ms communication blackout** while `safety_controller` is `active`:
   ```bash
   ros2 service call /fault_injector/trigger_blackout std_srvs/srv/Trigger "{}"
   ```
2. **Observe the safety latch:**
   Watch `/teleop/loop_metrics` transition to `watchdog_state: 1` (`WATCHDOG_SAFE_STOP`) and `/teleop/safe_cmd` ramp smoothly to zero. Even after the 500 ms blackout ends and packets resume, `safety_controller` **keeps motion gated** (preventing sudden jump-backs on stale poses).
3. **Fix it (explicit operator re-clutch):**
   ```bash
   ros2 service call /teleop/set_mode teleop_msgs/srv/SetTeleopMode \
     "{set_clutch: true, clutch_enabled: true}"
   ```
   `watchdog_state` returns to `0` (`WATCHDOG_OK`) and smooth teleop resumes.
4. **Deactivate & clean up:**
   ```bash
   ros2 lifecycle set /safety_controller deactivate
   ros2 lifecycle set /safety_controller cleanup
   ```

---

## Lab 4 — URDF, `tf2` & Cartesian DLS Kinematics

### Concept Overview
`robot_state_publisher` reads `six_dof_arm.urdf.xacro` and `/joint_states` to broadcast the kinematic `tf2` transform tree (`base_link` → `link1..6` → `ee_link` and `wrist_cam_link`). `cartesian_ik_node` uses **Eigen3** to compute the 6×6 geometric Jacobian $J(q)$ and solves **Damped Least Squares (DLS)** inverse velocity kinematics:

$$\dot{q} = J^T (J J^T + \lambda^2 I)^{-1} v_{\text{des}}$$

Near kinematic singularities ($\sigma_{\min} \to 0$), raw pseudo-inverse ($\lambda = 0$) explodes; DLS ($\lambda > 0$) trades tiny tracking error for bounded joint velocities.

```text
robot_state_publisher (URDF) ------------------> /tf, /tf_static -----> RViz2 / tf2_echo
                                                      ^
teleop_operator -> safety_controller -> cartesian_ik_node (/joint_states)
```

### Run Command
```bash
# Headless:
make lab4
# With RViz2 (Ubuntu X11 or Windows 11 WSLg):
make lab4 GUI=1
# or:
make lab4 WSLG=1
```

### ROS 2 CLI Inspection Checklist
```bash
ros2 topic echo /joint_states --once
ros2 run tf2_ros tf2_echo base_link ee_link
ros2 run tf2_ros tf2_echo link6 wrist_cam_link
ros2 run tf2_tools view_frames
ros2 param list /cartesian_ik_node
```

### "Break It & Fix It" Experiment
1. **Drive the arm into a singularity** and disable damping ($\lambda = 0$):
   ```bash
   ros2 param set /cartesian_ik_node drive_to_singularity true
   ros2 param set /cartesian_ik_node damping_lambda 0.0
   ```
   Watch Terminal 1 (`cartesian_ik_node` logs): `sigma_min` drops below `0.02` and `||dq_raw||` spikes dramatically while `||dq_clamped||` hits the joint velocity ceiling.
2. **Fix it with DLS damping:**
   ```bash
   ros2 param set /cartesian_ik_node damping_lambda 0.05
   ```
   Notice `||dq_raw||` immediately drops to a smooth, well-behaved value even at the same singular configuration. Restore normal teleop with:
   ```bash
   ros2 param set /cartesian_ik_node drive_to_singularity false
   ```

---

## Lab 5 — `ros2_control` HAL & 1 kHz Real-Time Loop Separation

### Concept Overview
Production robots decouple middleware (DDS, Python, planners) from deterministic control:
1. **`ros2_control` HAL:** `arm_hardware/SixDofArmHardware` implements `hardware_interface::SystemInterface` around a simulated `MockVendorSdk`, managed by `controller_manager` with `joint_state_broadcaster` and `forward_position_controller`.
2. **1 kHz Lock-Free RT Bridge:** `rt_bridge_node` runs a dedicated 1 kHz `std::thread` (`clock_nanosleep`, optional `SCHED_FIFO`, zero heap allocations) communicating with ROS 2 callbacks via wait-free **SPSC ring buffers**.

```text
cartesian_ik_node ---> /forward_position_controller/commands ---> controller_manager
                                                                   (SixDofArmHardware)
                                                                          |
                                                                   /joint_states

/teleop/safe_cmd ---> [ROS 2 sub] ==(SPSC Ring)==> [1 kHz RT Thread] ==(SPSC Ring)==> /rt_bridge/loop_metrics
```

### Run Command
```bash
make lab5
# Or with RViz2:
make lab5 GUI=1   # or WSLG=1
```

### ROS 2 CLI Inspection Checklist
```bash
ros2 control list_hardware_components
ros2 control list_hardware_interfaces
ros2 control list_controllers
ros2 topic echo /rt_bridge/loop_metrics
```

### "Break It & Fix It" Experiment
1. **Record baseline 1 kHz jitter** on `/rt_bridge/loop_metrics` (observe `jitter_p50_us`, `jitter_p95_us`, `jitter_p99_us`).
2. **Inject a blocking mutex + heap allocation + 1.5 ms stall** inside the 1 kHz RT loop:
   ```bash
   ros2 param set /rt_bridge_node inject_rt_fault true
   ```
   Watch `jitter_p99_us` spike past `1500` µs on `/rt_bridge/loop_metrics`—demonstrating why `malloc`/`new` and contended mutexes are forbidden in real-time control loops.
3. **Fix it:**
   ```bash
   ros2 param set /rt_bridge_node inject_rt_fault false
   ```

---

## Lab 6 — Composable Zero-Copy Nodes, Time Sync & MCAP Recording

### Concept Overview
1. **Intra-Process Zero-Copy Composition:** Loading `SensorProducerComponent` and `ZeroCopyConsumerComponent` into a single `component_container` with `use_intra_process_comms=true` passes `std::unique_ptr<sensor_msgs::msg::Image>` directly by pointer—zero DDS serialization, zero `memcpy`.
2. **Time Synchronization:** `time_sync_logger` pairs `/wrist_cam/image_raw` and `/joint_states` using `message_filters.ApproximateTimeSynchronizer` and publishes alignment skew on `/sync/skew_ms`.
3. **MCAP Recording & Inspection:** `ros2 bag record -s mcap` captures high-throughput episodes in MCAP format, verified offline by `mcap_inspector`.

```text
+--- teleop_zero_copy_container (intra_process=true) ---+
| SensorProducerComponent --(unique_ptr)--> ZeroCopyConsumerComponent |
+-------------------------------------------------------+
         | /wrist_cam/image_raw                                 | /zero_copy/last_ptr
         v                                                      v
  time_sync_logger <--- /joint_states (cartesian_ik_node)   [pointer check]
         |
         v /sync/skew_ms
```

### Run Command
```bash
make lab6
# Or with RViz2:
make lab6 GUI=1   # or WSLG=1
```

### ROS 2 CLI Inspection Checklist
```bash
ros2 component list
ros2 component types | grep teleop_core
ros2 topic echo /zero_copy/last_ptr
ros2 topic echo /sync/skew_ms
```

### "Break It & Fix It" Experiment
1. **Verify zero-copy pointer equality:**
   In Terminal 1 (`make lab6`), compare `TX frame=... ptr=0x...` from `sensor_producer` with `RX count=... ptr=0x...` from `zero_copy_consumer`—the memory addresses match identically.
2. **Break zero-copy** by disabling intra-process comms:
   ```bash
   ros2 launch teleop_bringup lab6_full_stack.launch.py use_intra_process_comms:=false
   ```
   Observe that `TX ptr` and `RX ptr` now differ because messages are serialized through DDS.
3. **Record an MCAP episode and verify timestamp alignment:**
   In Terminal 2 (`make shell`) while `make lab6` is running:
   ```bash
   rm -rf /tmp/teleop_episode
   ros2 bag record -s mcap -o /tmp/teleop_episode \
     /wrist_cam/image_raw /joint_states /teleop/safe_cmd
   # Press Ctrl+C after ~5 seconds
   ros2 bag info /tmp/teleop_episode
   ros2 run teleop_tools mcap_inspector /tmp/teleop_episode --max-skew-ms 50.0
   ```
   `mcap_inspector` pairs every camera frame with its nearest joint state and reports `min`, `p50`, `p95`, and `max` alignment skew in milliseconds.

---

## Bonus Lab 7 — 3D Gazebo Harmonic Physics & Live Camera Simulation

### Concept Overview
While Labs 1–6 use a lightweight deterministic HAL so everything runs in seconds, `make sim` swaps the `ros2_control` hardware plugin to `gz_ros2_control/GazeboSimSystem` inside **Gazebo Harmonic**. The 6-DoF arm sits bolted onto a 0.78 m pedestal in `teleop_arena.sdf`, subject to real rigid-body inertia, gravity, and joint dynamics, while a simulated `640x480` RGB camera on `wrist_cam_link` renders the tabletop target blocks at 20 Hz into `/wrist_cam/image_raw` via `ros_gz_bridge`.

```text
teleop_operator -> safety_controller -> cartesian_ik_node
                                               |
                                               v /forward_position_controller/commands
+-------------------------------------------------------------------+
| Gazebo Harmonic (teleop_arena.sdf + gz_ros2_control)              |
|  - 6-DoF rigid-body physics + joint dynamics                      |
|  - 640x480 RGB wrist camera sensor -> ros_gz_bridge               |
+-------------------------------------------------------------------+
         | /joint_states                    | /wrist_cam/image_raw, /clock
         +------------------> RViz2 <-------+
                              (RobotModel + TF + Wrist Camera Image)
```

### Run Command
```bash
# Windows 11 WSL2 (WSLg) with Gazebo 3D GUI + RViz2:
make sim WSLG=1

# Ubuntu Linux (X11) with Gazebo 3D GUI + RViz2:
make sim GUI=1

# Headless physics server:
make sim
```

### ROS 2 & Gazebo CLI Inspection Checklist
In Terminal 2 (`make shell`):
```bash
ros2 control list_hardware_components
ros2 control list_controllers
ros2 topic hz /clock
ros2 topic hz /wrist_cam/image_raw
gz topic -l | grep wrist_cam
```

### "Break It & Fix It" Experiment
1. **Capture a live 3D simulation episode to MCAP** (real Gazebo physics + rendered RGB frames):
   ```bash
   rm -rf /tmp/gazebo_episode
   ros2 bag record -s mcap -o /tmp/gazebo_episode \
     /wrist_cam/image_raw /joint_states /teleop/safe_cmd
   # Press Ctrl+C after ~5 seconds
   ros2 run teleop_tools mcap_inspector /tmp/gazebo_episode --max-skew-ms 50.0
   ```
2. **Test `use_sim_time` mismatch:** Launch a listener without `--ros-args -p use_sim_time:=true` (`ros2 topic delay /wrist_cam/image_raw`) vs with `use_sim_time:=true`—see how mixing wall-clock and `/clock` skews latency measurements.
