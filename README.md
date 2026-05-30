# Dual-Arm Panda Manipulation Simulation

This repository contains a ROS 2 and Gazebo simulation setup for coordinated dual-arm Panda manipulation using MoveIt 2, `ros2_control`, and Gazebo Sim.
The project demonstrates two Panda arms grasping and moving a shared object in simulation. Both arms are planned together using MoveIt 2, while the Panda grippers are controlled through ROS 2 trajectory controllers.

**Key Features:**
- Dual-arm Panda simulation in Gazebo
- Synchronized motion planning for both arms
- Independent gripper controllers for left and right hands
- Mimic joint support for Panda fingers
- Shared object manipulation using a cooperative bar
- C++ demo for grasping, lifting, moving, and releasing the object


**Tested on:**
- ROS 2 Humble
- Gazebo Sim 6.17.1 / Ignition Gazebo Fortress
- ros2_control

**Demo video:**

[![Demo Video](https://github.com/EhtishamAshraf/dual-arm-manipulation/blob/59f014ee195bb6e06bb1b991860cdc606f412934/assets/1.png)](https://youtu.be/q22jv_Z3vqA)

---

## Build and Launch Instructions

Go to the workspace and Build the packages:

```bash
colcon build
```

Source the workspace:

```bash
source install/setup.bash
```

Launch the MuJoCo ROS 2 Control simulation:

```bash
ros2 launch dual_arm_panda_moveit_config dual_arm.launch.py
```

Check active controllers:

```bash
ros2 control list_controllers
```

---


