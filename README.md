# Movensys Manipulator

ROS 2 packages, Docker compose configs, and end-to-end examples for driving
[Dobot CR3A/CR5A](https://www.movensys.com/) manipulators with the
[WMX R2](https://github.com/movensys/wmx-r2) motion control stack,
MoveIt 2 / NVIDIA Isaac cuMotion / cuRoboV2 planning, and perception via
Nvblox, YOLO, and AprilTag.

## Overview

This repository is a ROS 2 workspace package set that pairs the WMX motion
engine with a planning and perception stack on top of either Gazebo or
[NVIDIA Isaac Sim](https://github.com/movensys/movensys-simulation). It
supports three execution modes for every example:

- **Simulation**: pure simulation (Isaac Sim or Gazebo), no hardware
- **HIL**: hardware-in-the-loop, simulator visuals with the real WMX runtime
- **Real**: control of the real robot via WMX over EtherCAT

The included examples cover trajectory planning (MoveIt 2 OMPL or Isaac
cuMotion), AprilTag-driven pick-and-place, Nvblox obstacle avoidance, YOLO
object detection, AprilTag with Nvblox combined, and cuRoboV2 MPC obstacle
avoidance that replans around obstacles seen by the camera while the arm moves.

## Repository Layout

```
.
├── movensys_manipulator_description/      # URDF, meshes, Gazebo & RViz launch
├── movensys_manipulator_moveit_config/    # MoveIt 2 config, sim bridge, services
├── movensys_manipulator_isaac_ros_config/ # Isaac cuMotion, cuRoboV2 node + Isaac ROS launch
├── movensys_manipulator_perception/       # Camera bring-up, YOLO, AprilTag detectors
├── docker/                                # Compose stacks and Dockerfiles
├── doc/                                   # Step-by-step example walkthroughs
└── tools/                                 # Data collection and training utilities
```

## Packages

| Package | Description |
|---------|-------------|
| `movensys_manipulator_description`      | URDF/xacro, meshes, and RViz/Gazebo bring-up for the Dobot CR3A/CR5A arms |
| `movensys_manipulator_moveit_config`    | MoveIt 2 configuration, the `moveit2_api` service node (`/wmx/moveit2/*`), the simulator bridge, and the demo launches (trajectory, AprilTag pick-and-place, obstacle avoidance, YOLO, coverage pose, Quest VR teleop) |
| `movensys_manipulator_isaac_ros_config` | NVIDIA Isaac ROS launches — Isaac cuMotion planning plus Isaac AprilTag and Nvblox perception bridges — and the cuRoboV2 end-effector controller (`curobo_node.py`, `MoveEef` action, `/curobo/command` service, RViz cuRobo panel, EEF client) |
| `movensys_manipulator_perception`       | Perception nodes: AprilTag detection and YOLO OBB cube/dice detectors, with camera bring-up |

Motion executes on the servos over EtherCAT through
[WMX R2](https://github.com/movensys/wmx-r2), one controller per command path:

| Command path | Topic / action | WMX R2 controller |
|---|---|---|
| MoveIt 2 planned trajectory | `/movensys_manipulator_arm_controller/follow_joint_trajectory` | `joint_trajectory_controller` |
| MoveIt Servo stream (teleop) | `/movensys_manipulator_arm_controller/joint_trajectory` | `joint_position_controller` |
| cuRoboV2 MPC trajectory (replanned at 20 Hz) | `/dynamic_trajectory_controller/joint_trajectory` | `dynamic_trajectory_controller` |

In simulation `sim_bridge` takes all three paths and drives Isaac Sim or Gazebo
directly. See the WMX R2 repository for the underlying motion-control nodes.

## Examples

Each example has a dedicated walkthrough under [`doc/`](doc/). The numbered
prefix selects the scenario; the trailing letter selects the execution mode. The
numbers match the Isaac Sim scene names in
[`movensys-simulation`](https://github.com/movensys/movensys-simulation). The cuRoboV2
walkthroughs (`7a`-`7c`) are the exception: they reuse the obstacle-avoidance
scenes `5a`-`5c`.

| #  | Scenario                          | Simulation                                            | HIL                                            | Real                                            |
|----|-----------------------------------|-------------------------------------------------------|------------------------------------------------|-------------------------------------------------|
| 3  | Trajectory planning               | [3a](doc/3a_trajectory_simulation.md)                 | [3b](doc/3b_trajectory_hil.md)                 | [3c](doc/3c_trajectory_real.md)                 |
| 4  | AprilTag pick-and-place           | [4a](doc/4a_apriltag_simulation.md)                   | [4b](doc/4b_apriltag_hil.md)                   | [4c](doc/4c_apriltag_real.md)                   |
| 5  | Nvblox obstacle avoidance         | [5a](doc/5a_nvblox_simulation.md)                     | [5b](doc/5b_nvblox_hil.md)                     | [5c](doc/5c_nvblox_real.md)                     |
| 6  | AprilTag + Nvblox                 | [6a](doc/6a_apriltag_nvblox_simulation.md)            | [6b](doc/6b_apriltag_nvblox_hil.md)            | [6c](doc/6c_apriltag_nvblox_real.md)            |
| 7  | VLA application (RoboPoly)        | [1a](https://github.com/movensys/movensys-intelligence/blob/main/movensys_sample/doc/1a_robopoly_simulation.md) | n/a              | [1c](https://github.com/movensys/movensys-intelligence/blob/main/movensys_sample/doc/1c_robopoly_real.md) |
| 8  | YOLO pick-and-place               | [8a](doc/8a_yolo_simulation.md)                       | [8b](doc/8b_yolo_hil.md)                       | [8c](doc/8c_yolo_real.md)                       |
| 7  | cuRoboV2 obstacle avoidance       | [7a](doc/7a_curobo_simulation.md)                     | [7b](doc/7b_curobo_hil.md)                     | [7c](doc/7c_curobo_real.md)                     |

Also provided:

- A ROS 2 API example, [`doc/3d_api_example.md`](doc/3d_api_example.md)
- Meta Quest VR teleoperation through MoveIt Servo,
  [`doc/quest_servo_teleop.md`](doc/quest_servo_teleop.md)
- RGB recording and video conversion,
  [`doc/8d_recording.md`](doc/8d_recording.md)
- Host-setup guides, [`doc/1_setup.md`](doc/1_setup.md) and
  [`doc/2_docker.md`](doc/2_docker.md)

## Requirements

- Ubuntu 22.04 or 24.04
- ROS 2 Humble or Jazzy
- Docker with `docker compose` (the workspace runs inside a container)
- An NVIDIA GPU and Isaac ROS prerequisites for the `isaac-ros_*` images
  (see the [Isaac ROS getting-started guide](https://nvidia-isaac-ros.github.io/getting_started/index.html))
- The [`movensys-simulation`](https://github.com/movensys/movensys-simulation) repo for Isaac Sim scenes

## Quick Start

### 1. Configure the host environment

Add the following to your `~/.bashrc` (adjust the variables for your setup):

```
export ROS_DOMAIN_ID=70                         # any free domain id
export ROS_DISTRO=jazzy                         # {jazzy, humble}
export MOVENSYS_ROS_VERSION=isaac-ros_4.1       # {general, intel-xpu, isaac-ros_4.1, isaac-ros_3.2}
export CPU_ARCH=x86-64                          # {x86-64, arm64}
export MANIPULATOR_MODEL=dobot_cr3a             # {dobot_cr3a, dobot_cr5a}
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

source ~/workspaces/movensys_ws/src/movensys-manipulator/docker/mros.bash
```

```
xhost +local:docker
source ~/.bashrc
```

### 2. Raise CycloneDDS socket buffers

```
sudo tee /etc/sysctl.d/99-network-buffers.conf << 'EOF'
net.core.rmem_max=67108864
net.core.rmem_default=67108864
net.core.wmem_max=67108864
net.core.wmem_default=67108864
EOF

sudo sysctl -p /etc/sysctl.d/99-network-buffers.conf
```

### 3. Clone the repository

```
mkdir -p ~/workspaces/movensys_ws/src
cd ~/workspaces/movensys_ws/src
git clone https://github.com/movensys/movensys-manipulator.git
```

### 4. Build and start the container

```
cd ~/workspaces/movensys_ws/src/movensys-manipulator/docker
docker compose -f ${MOVENSYS_ROS_VERSION}.yaml -f movensys_manipulator.${CPU_ARCH}.yaml down
docker compose -f ${MOVENSYS_ROS_VERSION}.yaml -f movensys_manipulator.${CPU_ARCH}.yaml build
docker compose -f ${MOVENSYS_ROS_VERSION}.yaml -f movensys_manipulator.${CPU_ARCH}.yaml up -d
```

Verify the container is healthy:

```
docker logs movensys_manipulator_container -f
```

Enter the container shell:

```
mros
```

### 5. Run an example

Pick a walkthrough from the table above (for instance,
[`doc/3a_trajectory_simulation.md`](doc/3a_trajectory_simulation.md)) and
follow its steps. A typical run is: open the matching scene from
`movensys-simulation` in Isaac Sim (or launch Gazebo), start the sim bridge,
launch MoveIt 2 or cuMotion, and trigger the trajectory test.

## Related Repositories

- [wmx-r2](https://github.com/movensys/wmx-r2) — Core WMX R2 motion control packages
- [wmx-r2-doc](https://github.com/movensys/wmx-r2-doc) — Documentation site for the WMX R2 stack
- [movensys-simulation](https://github.com/movensys/movensys-simulation) — Isaac Sim USD scenes used by the examples here
- [movensys-intelligence](https://github.com/movensys/movensys-intelligence) — VLM-driven task planning

## License

Released under the MIT License. See [`LICENSE.txt`](LICENSE.txt) for details.
