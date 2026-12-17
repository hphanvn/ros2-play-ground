# Operator teleoperation command sent over the DDS link.

# Monotonic sequence number used by the safety node to drop stale or reordered packets
uint64 seq

# Origin timestamp from the operator node for latency/jitter measurement
builtin_interfaces/Time stamp

# Desired end-effector linear/angular velocity (m/s, rad/s) in the reference frame
geometry_msgs/TwistStamped delta_pose

# Dead-man clutch: robot only executes motion while true
bool clutch_engaged

# Normalized gripper command in [0.0 (open), 1.0 (closed)]
float32 gripper_cmd
