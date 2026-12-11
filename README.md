# Physical-AI-Robot-Lab

An open-source simulation laboratory for an **ABB IRB1200-5/0.9** manipulator built with **ROS 2 Jazzy**, **Gazebo Harmonic**, **ros2_control**, and **MoveIt 2**.

## Overview

This repository provides a reproducible, modular ROS 2 simulation stack for the ABB IRB1200-5/0.9 industrial arm and a two-finger parallel gripper inside a seeded laboratory environment.

**Current Scope:**
- Reproducible ABB IRB1200-5/0.9 description, `ros2_control` joint trajectory control, and Gazebo Harmonic physics integration
- MoveIt 2 motion planning (joint-space and Cartesian `tool0` poses) with planning-scene collision checking
- Two-finger gripper free-space actuation and deterministic seeded Gazebo laboratory scene generation

> **Boundary Note:** The current `main` branch verifies headless Gazebo control, MoveIt 2 collision-aware planning, and free-space gripper actuation (`open -> close -> open`). Contact-based grasping, RGB-D perception pipelines, and VLA/policy inference are not part of the verified `main` baseline.

---

## System Architecture

```text
+-------------------------------------------------------------------+
|                     Bringup & Verification                        |
|   abb_lab_bringup  |  scripts/run_and_verify_*.sh (headless)      |
+-------------------------------------------------------------------+
           |                                      |
           v                                      v
+-------------------------------+    +------------------------------+
|     Motion Planning Layer     |    |     Simulation & Lab         |
|  abb_lab_moveit_config        |    |  abb_lab_gazebo              |
|  (SRDF, KDL, OMPL,            |    |  abb_lab_lab                 |
|   FollowJointTrajectory)      |    |  (SDF worlds, scene seeds)   |
+-------------------------------+    +------------------------------+
           |                                      |
           +------------------+-------------------+
                              v
+-------------------------------------------------------------------+
|                   Control & Robot Description                     |
|  abb_lab_control  |  abb_lab_gripper  |  abb_lab_description      |
|  (GazeboSimSystem, JSB, JTC, ParallelGripperCommand, URDF/xacro)  |
+-------------------------------------------------------------------+
```

### ROS 2 Packages (`ros2_ws/src/`)

| Package | Role |
| --- | --- |
| `abb_lab_description` | Pinned ABB IRB1200-5/0.9 CAD meshes/xacro (SHA-256 verified) and fixed-base `GazeboSimSystem` URDF composition |
| `abb_lab_control` | 6-DOF `JointStateBroadcaster` (JSB) and `JointTrajectoryController` (JTC) configurations with command limiters |
| `abb_lab_gazebo` | Minimal Gazebo Harmonic world, ordered spawn/controller launch, and runtime ROS-message verification |
| `abb_lab_moveit_config` | MoveIt 2 SRDF (`base_link` to `tool0`), joint limits, KDL kinematics, OMPL planner, and planning-scene collision checks |
| `abb_lab_gripper` | Two-finger parallel gripper xacro (`two_finger_right_joint` + mirrored left finger) and `ParallelGripperCommand` config |
| `abb_lab_lab` | Laboratory SDF world (`manipulation_lab.sdf`) and deterministic seeded object-layout generator |
| `abb_lab_bringup` | Integrated headless launch chaining Gazebo, `ros2_control`, arm JTC, and gripper controller |

---

## Key Capabilities (Verified)

All capabilities below are verified on `main` via automated source tests and clean headless simulation runs:

- **Robot Description & Provenance:** Pinned IRB1200-5/0.9 visual/collision meshes validated by SHA-256 checksums (`test_abb_irb1200_assets.py`) and URDF expansion checks.
- **Gazebo Harmonic & `ros2_control`:** Spawns `abb_irb1200` in Gazebo Harmonic, claims 6 position command interfaces and 18 state interfaces via `GazeboSimSystem`, activates JSB/JTC with `enforce_command_limits=true`, and executes `FollowJointTrajectory` goals with zero fixed-base drift.
- **MoveIt 2 Planning & Collision Rejection:** Plans and executes collision-free joint routes and `HOME -> tool0 pose -> HOME` trajectories using KDL + OMPL; rejects both pose and joint goals when a collision object blocks the target in the planning scene.
- **Seeded Laboratory & Gripper Actuation:** Generates deterministic seeded Gazebo scenes (varying object positions and directional-cube yaw across seeds) and executes free-space `ParallelGripperCommand` (`open -> close -> open`) sequences with mirrored finger states.

---

## Quick Start (Build & Run)

### Prerequisites

- Ubuntu 24.04 (native or WSL2)
- ROS 2 Jazzy
- Gazebo Harmonic (`ros_gz` / `gz_ros2_control`)
- MoveIt 2 (`moveit`)

### 1. Verify Environment & Build Workspace

```bash
source /opt/ros/jazzy/setup.bash
./scripts/verify_ros_environment.sh

cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### 2. Run Headless Verification Suites

Each script builds an isolated ephemeral overlay, launches the simulation stack, runs automated ROS runtime checks, and cleans up spawned processes:

```bash
# 1) ABB description unit & URDF expansion checks
./scripts/build_and_test_abb_description.sh

# 2) Gazebo Harmonic + ros2_control trajectory verification
./scripts/run_and_verify_irb1200_headless.sh

# 3) MoveIt 2 planning & planning-scene collision rejection verification
./scripts/run_and_verify_irb1200_moveit_headless.sh

# 4) Seeded laboratory scene + two-finger gripper actuation verification
./scripts/run_and_verify_irb1200_gripper_lab_headless.sh
```

### 3. Manual Launch Examples

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash

# Arm-only Gazebo + ros2_control
ros2 launch abb_lab_gazebo irb1200_headless.launch.py

# Arm + MoveIt 2 move_group
ros2 launch abb_lab_moveit_config irb1200_moveit_headless.launch.py

# Arm + two-finger gripper + seeded lab world
ros2 launch abb_lab_bringup irb1200_gripper_lab_headless.launch.py
```

---

## Demo

> **Placeholder — Media Assets Pending:** Replace the paths below once recorded RViz / Gazebo screenshots and GIFs are committed to the repository.

- **MoveIt 2 Trajectory & Collision-Checking Demo:** `docs/images/irb1200-moveit-gazebo-demo.gif` *(placeholder)*
- **Seeded Laboratory & Two-Finger Gripper Scene:** `docs/images/irb1200-gripper-lab.png` *(placeholder)*

```markdown
<!-- Uncomment after adding demo media under docs/images/ -->
<!-- ![ABB IRB1200 MoveIt 2 Gazebo Demo](docs/images/irb1200-moveit-gazebo-demo.gif) -->
<!-- ![Seeded Gripper Lab Scene](docs/images/irb1200-gripper-lab.png) -->
```
