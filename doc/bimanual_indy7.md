# Bi-manual Indy7 Cell (`indy7_bimanual`)

Two Neuromeka Indy7 v3 arms mounted sideways on a central column above a table,
each with a two-finger gripper. MoveIt 2 can plan and execute for the left arm,
the right arm, or both arms together. Both-arm plans keep the arms and their
grippers clear of each other along the whole motion. The grippers are opened and
closed with a service call. See [Grippers](#grippers).

This model supports less than the Dobot models. See
[What is not supported yet](#what-is-not-supported-yet).

## Names

| Thing | Name |
|-------|------|
| Model | `MANIPULATOR_MODEL=indy7_bimanual` |
| Planning groups | `left_arm`, `right_arm`, `both_arms` |
| Named states (each planning group) | `zero`, `ready` |
| End effectors | `left_gripper`, `right_gripper` |
| Arm joints | `left_arm_joint0` … `left_arm_joint5`, `right_arm_joint0` … `right_arm_joint5` |
| Gripper joints | `left_arm_picker_1_joint` and `right_arm_picker_1_joint` drive the grippers. Each gripper has eleven more joints, which follow them. |
| Tool flange frames | `left_arm_tcp`, `right_arm_tcp` |
| Grasp frames | `left_arm_grasp`, `right_arm_grasp` |
| Gripper services | `/wmx/left_arm/set_gripper`, `/wmx/right_arm/set_gripper` |
| Planning frame | `world_manipulator` |
| Controllers | `/left_arm_controller/follow_joint_trajectory`, `/right_arm_controller/follow_joint_trajectory` |

`world_manipulator` is at the centre of the cell base on the floor, Z up. The
cell faces −Y and the left arm is the one at +X. The table top is at z = 0.8 m,
and the `table` frame sits at its centre. `ready` holds each gripper straight
down with its grasp frame 0.25 m above the table.

## Execution Procedure

The commands set the model for one command at a time. To make it the default,
set `MANIPULATOR_MODEL=indy7_bimanual` in `~/.bashrc` and recreate the container
(see [`2_docker.md`](2_docker.md)).

### Step 0: Build once
New model files are only installed by a build.
```
mros colcon build --symlink-install
```

### Step 1 (optional): Look at the model
Opens RViz with a slider for each of the 12 arm joints and one for each gripper.
Zoom out to see the arms.
The saved camera view is set for the smaller Dobot arms.
```
mros env MANIPULATOR_MODEL=indy7_bimanual ros2 launch movensys_manipulator_description movensys_manipulator_rviz.launch.py
```

### Step 2: Run the simulator bridge with joint-state loopback
`loopback:=true` publishes the commanded joint positions as `/joint_states`, so
MoveIt can run on its own, without a simulator. For the Isaac Sim scenes of this
cell, see `indy7_bimanual/README.md` in the `movensys-simulation` repository.
```
mros env MANIPULATOR_MODEL=indy7_bimanual ros2 launch movensys_manipulator_moveit_config sim_bridge.launch.py loopback:=true
```
This starts one bridge per arm, `sim_bridge_left` and `sim_bridge_right`.
Both arms start at `zero` with their grippers open.

### Step 3: Launch MoveIt2's OMPL
```
mros env MANIPULATOR_MODEL=indy7_bimanual ros2 launch movensys_manipulator_moveit_config moveit.launch.py use_sim_time:=false
```
RViz opens with `both_arms` selected and, as in Step 1, needs zooming out. In
the MotionPlanning panel, choose a planning group, set the goal either by
picking `ready` under Goal State or by dragging the marker at the flange, then
press **Plan & Execute**. With `both_arms` there is one marker per arm.

## Grippers

Each bridge opens and closes the gripper of its arm. `true` closes and `false`
opens. Use `/wmx/right_arm/set_gripper` for the right arm.
```
mros ros2 service call /wmx/left_arm/set_gripper std_srvs/srv/SetBool '"{data: true}"'
mros ros2 service call /wmx/left_arm/set_gripper std_srvs/srv/SetBool '"{data: false}"'
```
The call returns at once. In Isaac Sim the fingers then take about a second, and a
closing gripper stops at an object between its pads and holds it. With
`loopback:=true` the fingers jump to the commanded position.

Call the service when the arm has stopped. The bridge answers a call by telling
the arm to stay where `/joint_states` reports it at that moment. In Isaac Sim an
arm was about 10 mrad short of its goal when MoveIt reported a motion as
finished, and at rest a second later.

- Each finger hangs on two parallel bars, so it keeps its direction while it
  swings inwards. `picker_1_joint` is the angle of those bars in radians. At 0
  the gripper is open, with 95 mm between the pads. At 0.9441 it is closed, with
  the pads touching. Every other joint of the gripper mimics `picker_1_joint`,
  because one motor moves the whole linkage.
- The pads move on an arc. When they meet they are 15.7 mm further from the
  flange than when the gripper is open.
- A grasp frame lies where the pads meet, 183.2 mm beyond the flange face. Its
  Z axis points along the gripper and its X axis is the direction the fingers
  move in. A pose goal for an arm can name this frame as its link. Pads that
  close on something up to 45 mm wide hold it within 1.2 mm of this frame
  along Z.
- For an opening in between, send the angle to Isaac Sim yourself. Pads `w` mm
  apart need `0.7908 - asin((w - 16.8) / 110)` rad, which is 0.532 for 45 mm:

  ```bash
  mros ros2 topic pub --once /joint_command sensor_msgs/msg/JointState '"{name: [left_arm_picker_1_joint], position: [0.532]}"'
  ```
- MoveIt knows each gripper as the end effector of its arm and plans around it.
  It does not move the fingers. `left_gripper` and `right_gripper` have the
  states `open` and `closed`, but there is no controller for the finger joints,
  so a plan for a gripper cannot be executed.
- The gripper is a simplified model. See the header of
  [`gripper.xacro`](../movensys_manipulator_description/urdf/indy7_bimanual/gripper.xacro)
  for what it leaves out.

## What is not supported yet

- **Gazebo.** There are no Gazebo files. The Isaac Sim scenes are in the
  `movensys-simulation` repository, under `indy7_bimanual`. Any other simulator
  has to publish all 36 joints of the model on `/joint_states`, apply the
  `sensor_msgs/JointState` position commands on `/joint_command` by joint name,
  and move the joints of a gripper that mimic `picker_1_joint` along with it.
  Each command message carries the six joints of one arm and
  `picker_1_joint` and `picker_2_joint` of its gripper.
- **`moveit2_api` and MoveIt Servo.** Both drive a single arm group, so
  `moveit.launch.py` does not start them for this model. This also rules out
  the keyboard, hand and Quest teleoperation and the `/wmx/moveit2/*` services.
- **The demos** (trajectory test, coverage pose, AprilTag, Nvblox, YOLO) and
  Isaac cuMotion.
- **The real robot.**

## Where the numbers come from

- Arm kinematics, inertias, limits and meshes: Neuromeka's `indy-ros2`
  repository. See
  [`assets/README.md`](../movensys_manipulator_description/urdf/indy7_bimanual/assets/README.md).
- Arm mount poses and the table and column dimensions: the cell CAD, as built
  into the Isaac Sim cell asset. The table and column are boxes, not CAD meshes.
- Gripper: the mesh of the Dobot CR3A model's gripper, split into a housing,
  two fingers and the bars that carry them. The pivots are measured from that
  mesh. Its outline is that of the DH-Robotics AG-160-95, and weight,
  force and closing time are from that gripper's data sheet. See
  [`assets/README.md`](../movensys_manipulator_description/urdf/indy7_bimanual/assets/README.md).
- Collision pairs that are skipped: generated with MoveIt's `collisions_updater`.
  See the comment in `movensys_manipulator.srdf`.
