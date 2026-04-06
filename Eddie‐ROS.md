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

TODO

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

Eddie-ROS supports direct wrench (force/torque) control at the end-effector. This can be used for tasks requiring contact force regulation, such as pulling or pushing objects.

### Sending Force Commands

Force control is accessed through the force control action server:
- `right_arm/force_control`

To apply a force in the X direction for up to 10 seconds:

```bash
ros2 action send_goal right_arm/force_control eddie_ros/action/ForceControl \
  '{ wrench: { force: { x: 5.0, y: 0.0, z: 0.0 }, torque: { x: 0.0, y: 0.0, z: 0.0 } }, duration: 10.0 }'
```

### Robotiq Force-Torque Sensor

- Addition to Robif2b

# Visualizations

## Error Plots

## FT Data Plots