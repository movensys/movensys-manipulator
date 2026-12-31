# Bi-manual Indy7 Cell (`indy7_bimanual`)

Two Neuromeka Indy7 v3 arms mounted sideways on a central column above a table,
each with a two-finger gripper. MoveIt 2 can plan and execute for the left arm,
the right arm, or both arms together. Both-arm plans keep the arms and their
grippers clear of each other along the whole motion. The grippers are opened and
closed with a service call. See [Grippers](#grippers). Both arms can also be
driven by hand, with the two controllers of a Meta Quest. See
[Quest teleoperation](#quest-teleoperation).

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
| Gripper position topics | `/sim_bridge_left/gripper_position`, `/sim_bridge_right/gripper_position` |
| Planning frame | `world_manipulator` |
| Controllers | `/left_arm_controller/follow_joint_trajectory`, `/right_arm_controller/follow_joint_trajectory` |
| MoveIt Servo nodes | `servo_node_left`, `servo_node_right` |
| Teleoperation nodes | `quest_servo_teleop_left`, `quest_servo_teleop_right` |
| Plan-is-running flags | `/moveit2_trajectory/left_arm/execution_active`, `/moveit2_trajectory/right_arm/execution_active` |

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

The launch file also starts one MoveIt Servo node per arm. Only the
[Quest teleoperation](#quest-teleoperation) uses them.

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

To set a gripper anywhere between open and closed, publish a number from 0
(open) to 1 (closed) on the position topic of its bridge. This is what the Quest
trigger uses. Use `/sim_bridge_right/gripper_position` for the right arm.
```
mros ros2 topic pub --once /sim_bridge_left/gripper_position std_msgs/msg/Float64 '"{data: 0.5}"'
```
An arm at rest is told to hold the position it was last sent to, so it does not
have to have stopped first.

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

## Quest teleoperation

Each controller of a Meta Quest drives the arm the operator sees on that side. While the grip of a
controller is held, the flange of that arm follows the hand, in position and in
orientation, one to one. The gripper of that arm follows the index trigger.

```
teleoperation container               manipulator container
quest_pose_node
  controller_pose_right, joy_right ─► quest_servo_teleop_left  ─► servo_node_left  ─► sim_bridge_left  ─┐
  controller_pose_left,  joy_left  ─► quest_servo_teleop_right ─► servo_node_right ─► sim_bridge_right ─┴─► /joint_command
```

Each arm has a teleoperation node, a MoveIt Servo node and a bridge of its own,
so the arms are driven independently. A trigger reaches the bridge of its arm
on the gripper position topic.

It needs ROS 2 Jazzy in both containers. On Humble, MoveIt Servo takes no pose
commands and the teleoperation node is not built. Both containers must share
`ROS_DOMAIN_ID` and use `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`. The Quest is
connected as `doc/3_quest_pose.md` in the `movensys-teleoperation` repository
describes.

### Running it

Start the bridge and MoveIt first: as in steps 2 and 3 above, or with Isaac Sim
as `indy7_bimanual/README.md` in the `movensys-simulation` repository describes.

**1. Bring both arms to `ready`.** In RViz choose the planning group
`both_arms` and the goal state `ready`, and press **Plan & Execute**. Servo does
not move an arm that is close to a singularity, and `zero`, where the arms
start, is one. Until an arm has moved for the first time, its Servo node logs
`Waiting to receive robot state update.` once a second.

**2. Start the Quest publisher for both controllers.**
```
mtele ros2 run quest_pose_publisher quest_pose_node --ros-args -p hand:=both -p pose_source:=grip -p cloudxr_accept_eula:=true
```
With Isaac Sim, add `-p use_sim_time:=true`. The teleoperation nodes compare the
time stamp of every pose with their own clock, and without it they refuse the
grip with `Clutch engage refused: pose is ... ms old`.

**3. Start the teleoperation nodes.** With Isaac Sim, use `use_sim_time:=true`.
```
mros env MANIPULATOR_MODEL=indy7_bimanual ros2 launch movensys_manipulator_moveit_config quest_servo_teleop.launch.py use_sim_time:=false
```
Each node logs `Servo switched to POSE mode.` Start this launch file again
whenever `moveit.launch.py` has been restarted, because a new Servo node has to
be switched again.

### Operating

- **Grip.** Hold it and the flange follows what the hand does from then on.
  Release it and the arm stops. Move the hand to a more comfortable place, hold
  the grip again and carry on: the arm does not jump.
- **Trigger.** The gripper closes as far as the trigger is pulled: released is
  open, half way is half closed, pulled home is closed. This works with or
  without the grip, so a hand can grasp without moving its arm. Starting the
  teleoperation does not move a gripper. Only a trigger that changes does.
  To have the trigger switch the gripper between open and closed instead, remove
  `gripper_position_topic` from the two nodes in `quest_servo_teleop.yaml`.
- A hand that turns makes the gripper turn about the flange. The grasp frame is
  183 mm away from it, so it swings.
- A flange moves at up to 0.25 m/s and turns at up to 0.74 rad/s. A faster hand
  is followed at that speed until the flange has caught up. In Isaac Sim a
  flange was about 165 ms behind its hand.
- While MoveIt executes a plan for an arm, the teleoperation of that arm waits,
  even with the grip held, and carries on afterwards from where the plan left
  the arm. The other arm keeps following its controller. A plan for
  `both_arms` makes both wait.
- When the poses of a controller stop arriving, for example while the headset
  does not track it, its arm stops. When they return, the arm carries on from
  where it is.
- After each plan the Servo nodes log `Command type has not been set, cannot
  accept input`. That is the bridge reporting the plan in a message that Servo
  does not take during teleoperation. It can be ignored.

### Where the operator stands

As shipped, the operator faces the cell from the front, as when watching it on
a screen. A hand that moves forward moves its flange to +Y, away from the
operator, and a hand that moves to the left moves it to −X. Each controller
drives the arm the operator sees on that side: the right controller drives the
left arm of the cell.

To stand in the robot's place instead and look the way the cell faces, edit
`config/indy7_bimanual/quest_servo_teleop.yaml` and start the launch file again:

- Set `quest_axis_map` to `"y,-x,z"`. A hand that moves forward then moves its
  flange to −Y.
- Exchange `quest_pose_topic` and `enable_topic` between the two nodes. The
  left controller then drives the left arm.

### Settings

- [`config/indy7_bimanual/quest_servo_teleop.yaml`](../movensys_manipulator_moveit_config/config/indy7_bimanual/quest_servo_teleop.yaml)
  holds the parameters of the two teleoperation nodes. What they share is under
  `/**`. The controller, the Servo node, the flange frame and the gripper
  service of an arm are under the name of its node.
  [`quest_servo_teleop.md`](quest_servo_teleop.md) explains the parameters,
  among them the motion modes, which keep a hand to some directions only.
- A parameter is changed at run time for one node at a time:
  ```
  mros ros2 param set /quest_servo_teleop_left motion_mode translation
  mros ros2 param set /quest_servo_teleop_right motion_mode translation
  ```
- [`config/indy7_bimanual/servo.yaml`](../movensys_manipulator_moveit_config/config/indy7_bimanual/servo.yaml)
  holds the parameters of the two Servo nodes. `scale.linear` and
  `scale.rotational` set the speed limits.

### Collisions

As shipped, Servo's collision check is off. In Isaac Sim the physics stops an
arm at the table, at an object and at the other arm, and the arm comes away
again when the hand does. With `loopback:=true` nothing stops the arms. They
pass through the table and through each other.

The check is `check_collisions` in `servo.yaml`. It can also be switched while
everything runs:
```
mros ros2 param set /servo_node_left moveit_servo.check_collisions true
mros ros2 param set /servo_node_right moveit_servo.check_collisions true
```
Each node then checks its own arm and gripper against the rest of the robot
model: the other arm and its gripper, the column and the table. It does not know
the objects in the simulator, such as the crate and the bottles, nor collision
objects added to MoveIt's planning scene. Two things follow from how MoveIt
Servo 2.12 does this check:

- Within 30 mm of the other parts, Servo slows the arm down, and the closer the
  slower, whichever way the arm moves. So the arm leaves as slowly as it came.
  A gripper lowered at 80 mm/s stopped 7 mm above the table. When the hand then
  went back up in 2 s, the flange took 7 s or more to follow.
- Once two parts touch in the model, Servo does not move the arm in any
  direction, and MoveIt does not plan from there either. Two hands that moved
  towards each other as fast as Servo follows ended like this, with the grasp
  frames about 150 mm apart. To get out, switch the check off, let the arms
  follow the hands apart, and switch it on again.

## What is not supported yet

- **Gazebo.** There are no Gazebo files. The Isaac Sim scenes are in the
  `movensys-simulation` repository, under `indy7_bimanual`. Any other simulator
  has to publish all 36 joints of the model on `/joint_states`, apply the
  `sensor_msgs/JointState` position commands on `/joint_command` by joint name,
  and move the joints of a gripper that mimic `picker_1_joint` along with it.
  Each command message carries the six joints of one arm and
  `picker_1_joint` and `picker_2_joint` of its gripper.
- **`moveit2_api`, and the keyboard and hand teleoperation.** `moveit2_api`
  drives a single arm group, so `moveit.launch.py` does not start it for this
  model, and the `/wmx/moveit2/*` services are missing with it. The keyboard
  teleoperation talks to a Servo node called `servo_node`, which this model
  does not have, and the hand teleoperation has no configuration for it.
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
