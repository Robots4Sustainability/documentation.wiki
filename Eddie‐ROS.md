Eddie-ROS is the ROS 2 interface layer for the Eddie mobile manipulator platform. It provides Cartesian impedance control, force control, gripper control, and visualization for one or both Kinova Gen3 7-DOF arms mounted on the Kelo base.

This wiki covers the current features of the system and how to use them.

# Arm Control

Eddie-ROS controls the Kinova Gen3 arms through a real-time torque control loop and supports controlling the left arm, the right arm, or both arms simultaneously.

Which arm(s) to control is determined by the `arm_select` launch parameter. It accepts three values:
- `right`
- `left`
- `both`

To launch with a specific arm selection:

```bash
ros2 launch eddie_ros eddie.launch.py arm_select:=both
```

## Sending Movement Commands

Arm movements are commanded through ROS 2 action servers. Each arm exposes its own action server:
- `right_arm/arm_control` - for the right arm
- `left_arm/arm_control` - for the left arm

To send a movement goal (e.g., move the right arm end-effector by 10 cm in the Z direction relative to its current pose):

```bash
ros2 action send_goal /right_arm/arm_control eddie_ros/action/ArmControl \
  '{ target_pose: { position: { x: 0.0, y: 0.0, z: 0.1 }, orientation: { x: 0.0, y: 0.0, z: 0.0, w: 1.0 } } }'
```

<img width="600" alt="ee_axis" src="https://github.com/user-attachments/assets/78f22195-332b-462a-bb21-1e23641f8641" />

The target pose is interpreted as a relative transformation from the arm's current end-effector pose. When a goal is received, it is applied as:

```cpp
new_target = current_ee_pose * relative_transform
```

The action provides feedback with the current end-effector pose during execution, and returns the final pose on completion.

### Goal Lifecycle

| Result Code | Meaning |
| ----------- | ------- |
| `SUCCESS` (0) | The arm reached the target pose within the error threshold |
| `INVALID_GOAL` (1) | The goal was rejected (e.g., invalid pose) |
| `GOAL_TIMEOUT` (2) | The arm did not converge within the allowed time |
| `CANCELLED` (3) | The goal was canceled by the user |

> [!NOTE]
> Only one goal can execute per arm at a time. If a new goal is sent while another is running on the same arm, it will be rejected.

## Cartesian Control

The core control mode is **Cartesian impedance control**, implemented in the `compute_cartesian_ctrl` method. It runs continuously in both the Idle and Execute FSM states. This allows the arm to reach target poses while maintaining a compliant behavior.

### Control Loop

- **Error computation**: The Cartesian error between the target and current end-effector pose is computed using `KDL::diff(target_pose, current_pose)`, yielding a 6-DOF twist (3 linear + 3 angular components).
- **PID control**: Six independent PID controllers (one per DOF) convert the Cartesian error into a desired wrench (force/torque) in the world frame:
   - Position: `pid_{arm}_ee_pos_x`, `pid_{arm}_ee_pos_y`, `pid_{arm}_ee_pos_z`
   - Orientation: `pid_{arm}_ee_rot_x`, `pid_{arm}_ee_rot_y`, `pid_{arm}_ee_rot_z`
- **Wrench transformation**: The world-frame wrench is transformed into the end-effector frame using the inverse of the rotation matrix.
- **Inverse dynamics**: The desired EE wrench is resolved into joint torques using the KDL Recursive Newton-Euler (RNE) solver, which accounts for gravity compensation. Joint torques are saturated at `KINOVA_TAU_CMD_LIMIT`.

Gravity compensation is handled implicitly as part of Cartesian and force control. The RNE inverse dynamics solver computes the full dynamics including gravitational loads. When the target pose matches the current pose (i.e., zero error in Idle), the controller output is effectively pure gravity compensation, holding the arm in place.

### Elbow Orientation Constraint

Without additional constraints, the elbow often tilts into undesirable configurations during movement. To solve this, an orientation constraint on the elbow (at the Actuator 3 frame, half_arm_2_link) is applied.

The goal of the constraint is to keep the elbow's lateral axis (Y-axis) parallel to the robot base's horizontal plane (XY-plane).
- **Pose of Elbow:** The elbow link (`eddie_right_arm_half_arm_2_link`) position and orientation are computed via forward kinematics each cycle.
- **Tilt Detection:** The controller extracts the Y-axis unit vector ($Y_{local}$) from the elbow's current rotation matrix. The vertical component ($Y_z$) represents the "tilt error."
- **Restoring Torque:** If a tilt is detected, a restoring torque is calculated, where $K_{tilt}$ is the stiffness gain (set to 20.0 Nm/rad).:

$$\tau_{restore} = K_{tilt} \cdot \text{error} \cdot ({Y}_{local} \times {Z}_{world})$$
   
- **Wrench:** This torque is applied as an external wrench to the specific elbow segment index in the RNE solver.

## Gripper Control

Each arm can have a Robotiq 2F-85 gripper mounted and connected directly via the Kinova end effector hardware interface (pogo pins). Those grippers can then be controlled through dedicated action servers:

- `right_arm/gripper_control`
- `left_arm/gripper_control`

To open or close a gripper:

```bash
# Close the right gripper fully
ros2 action send_goal /right_arm/gripper_control eddie_ros/action/GripperControl \
  '{ target_position: 100.0, velocity: 20.0, force: 20.0 }'

# Open the right gripper fully
ros2 action send_goal /right_arm/gripper_control eddie_ros/action/GripperControl \
  '{ target_position: 0.0, velocity: 20.0, force: 20.0 }'
```

| Parameter | Range | Description |
| --------- | ----- | ----------- |
| `target_position` | 0.0 – 100.0 | 0.0 = fully open, 100.0 = fully closed |
| `velocity` | 0.0+ | Maximum closing/opening speed (omit for default) |
| `force` | 0.0+ | Maximum gripping force (omit for default) |

The action provides feedback with the current gripper position, velocity, and current draw during execution.

> [!NOTE]
> Because of the addition of the force-torque sensor, controlling the gripper is currently only possible via USB using the Robotiq hardware interface (separate from the Kinova API). Set `gripper_com_port` in the launch file to the USB serial port (e.g., `/dev/ttyUSB1`). This will launch the Robotiq `ros2_control` node alongside Eddie-ROS.

## Force Control

<img width="400" alt="Arm with gripper and force-torque sensor" src="https://github.com/user-attachments/assets/dfcbe145-997f-454f-a8d4-d92dffb6a51f" />

Eddie-ROS supports direct wrench (force/torque) control at the end-effector. This can be used for tasks requiring contact force regulation, such as pulling or pushing objects.

### Sending Force Commands

Force control is accessed through the force control action server:
- `right_arm/force_control`

To apply a force in the X direction for up to 10 seconds:

```bash
ros2 action send_goal right_arm/force_control eddie_ros/action/ForceControl \
  '{ wrench: { force: { x: 5.0, y: 0.0, z: 0.0 }, torque: { x: 0.0, y: 0.0, z: 0.0 } }, duration: 10.0 }'
```

| Parameter | Description |
| --------- | ----------- |
| `wrench.force` | Desired force at the end-effector (X, Y, Z) in Newtons |
| `wrench.torque` | Desired torque at the end-effector (X, Y, Z) in Nm |
| `duration` | Maximum time to apply the wrench (seconds) |

Goals are automatically rejected if:
- Any force component exceeds 20 N
- Any torque component exceeds 20 Nm
- The duration is <= 0

When a force control goal is active, the execute loop switches from the Cartesian PID controller to compute force control. This method applies the desired wrench directly as an external force at the end-effector segment in the inverse dynamics solver, producing the joint torques needed to exert the specified force.

### Tension Detection

The force control action server implements a tension-and-release detection pattern, for tasks like pulling a door component loose:

1. The desired wrench is applied continuously.
2. The controller monitors the X-axis force reading from the FT sensor.
3. Phase 1 (Tension): Waits for the measured force to exceed a tension threshold (currently 10 N), indicating the object is being stressed.
4. Phase 2 (Release): Once tension is detected, waits for the force to drop below a release threshold (currently 5 N), indicating the object has been separated.
5. On release detection, the goal succeeds and the arm returns to position control mode.

If the duration elapses before the release is detected, the goal times out.

| Result Code | Meaning |
| ----------- | ------- |
| `SUCCESS` (0) | Tension detected and object released |
| `INVALID_WRENCH` (1) | Wrench exceeds safety limits |
| `CANCELLED` (2) | Goal canceled by user |
| `TIMEOUT` (3) | Duration elapsed without detecting tension or release |

### Robotiq Force-Torque Sensor

The Robotiq FT-300-S force-torque sensor provides wrench measurements at the end-effector. It is required for force control feedback.

Like the gripper, the FT sensor communicates over a serial (USB) connection. To enable it, pass the COM port as a launch parameter:

```bash
ros2 launch eddie_ros eddie.launch.py ft_sensor_com_port:=/dev/ttyUSB0
```

If `ft_sensor_com_port` is left empty (the default), the FT sensor is not accessed and all force-related features that depend on sensor feedback (force control action server, publishing of force-torque data) will not be available.

The sensor is managed through the [robif2b](https://github.com/Robots4Sustainability/robif2b/tree/feature/robotiq-ft-300-s-support) library using the `robif2b_robotiq_ft_nbx` driver struct. The lifecycle is:

1. Configure: The serial device path and wrench output pointer are set.
2. Start: `robif2b_robotiq_ft_start()` initializes communication.
3. Update: `robif2b_robotiq_ft_update()` is called every control cycle (in both Idle and Execute states) to read fresh measurements.
4. Stop: `robif2b_robotiq_ft_stop()` is called during shutdown.

The wrench measurements are stored in `eddie_state`, containing [Fx, Fy, Fz, Tx, Ty, Tz] values.

# Visualizations

Eddie-ROS publishes several ROS 2 topics for real-time monitoring and visualization.

## RViz Robot Visualization

The robot can be visualized in real time in RViz2. Eddie-ROS publishes joint states for all configured arms and grippers, allowing the URDF model to be rendered with live joint positions.

### Joint State Publishing

Joint states are published on the `/joint_states` topic at **50 Hz**. The message includes:

- **Joint names**: e.g., `eddie_right_arm_joint_1` through `eddie_right_arm_joint_7`
- **Gripper joints**: e.g., `eddie_right_arm_robotiq_85_left_knuckle_joint`
- **Position, velocity, and effort** for each joint

### Launching with RViz

To launch the interface with RViz visualization:

```bash
# Real robot with RViz
ros2 launch eddie_ros eddie.launch.py ethernet_if:=<eth_interface> arm_select:=right show_rviz:=true

# Simulation with RViz
ros2 launch eddie_ros eddie.launch.py use_sim:=true arm_select:=both show_rviz:=true
```

The launch file handles:
- Processing the URDF via xacro from the `eddie_description` package
- Starting the `robot_state_publisher` node
- Launching RViz2 with the Eddie-specific configuration file

## Error Plots

Eddie-ROS publishes the Cartesian error (difference between target and current end-effector pose) for each arm, enabling real-time tracking of control performance.

### Published Topics

| Topic | Message Type | Description |
|-------|-------------|-------------|
| `/right_arm/cartesian_error` | `geometry_msgs/Twist` | Right arm EE error |
| `/left_arm/cartesian_error` | `geometry_msgs/Twist` | Left arm EE error |

These are published at **50 Hz**. The `linear` field contains the position error (X, Y, Z in meters) and the `angular` field contains the orientation error (X, Y, Z in radians).

<img width="800" alt="cartesian error visualizer" src="https://github.com/user-attachments/assets/a4cb3897-e203-4456-b943-60b9860d0c6c" />

### How to Plot

**Cartesian Error Visualizer:**

Use the dedicated [Cartesian Error Visualizer](https://github.com/Robots4Sustainability/cart-error-visualizer) tool. Follow the instructions in its repository.

## FT Data Plots

When the Robotiq FT-300-S sensor is connected, the raw force-torque measurements are published for monitoring and plotting on the topic `/ft_sensor_data` as `geometry_msgs/WrenchStamped`.

<img alt="ft_data" src="https://github.com/user-attachments/assets/ab8d865a-9841-4d1c-a8fc-1818b0d0de4d" />

This plot shows the FT sensor readings while running a force control goal to push an object on the car door loose.

> [!NOTE]
> This was a demo run with raised maximum force limits.

# State Machine

Eddie-ROS uses a finite state machine (FSM) to manage the robot's lifecycle. The FSM defines the following states and transitions:

```mermaid
stateDiagram-v2
    S_START --> S_CONFIGURE : E_STEP
    S_CONFIGURE --> S_IDLE : E_CONFIGURE_EXIT
    S_IDLE --> S_IDLE : E_STEP (no goal)
    S_IDLE --> S_EXECUTE : E_IDLE_EXIT_EXECUTE (goal received)
    S_IDLE --> S_COMPILE : E_IDLE_EXIT_COMPILE
    S_COMPILE --> S_EXECUTE : E_COMPILE_EXIT
    S_EXECUTE --> S_EXECUTE : E_STEP (goal running)
    S_EXECUTE --> S_IDLE : E_EXECUTE_EXIT_IDLE (goal complete)
```

| State | Behaviour |
| ----- | --------- |
| Configure | Initializes hardware (arms, grippers, FT sensor), builds KDL chains, creates action servers and publishers. Transitions to Idle on completion. |
| Idle | Runs Cartesian control in a hold-position mode (gravity compensation with zero Cartesian error). Monitors execution flags: when an action goal sets a flag, transitions to Execute. |
| Execute | Runs Cartesian or force control with active targets from action goals. Reads FT sensor data, updates hardware. When all execution flags are cleared (goals completed), transitions back to Idle. |

> [!NOTE]
> In the current implementation, the compile step is skipped.
> In the Idle state, the arms are actively controlled (holding position via gravity compensation).