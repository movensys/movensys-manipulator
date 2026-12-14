# Bi-manual Indy7 Cell (`indy7_bimanual`)

Two Neuromeka Indy7 v3 arms mounted sideways on a central column above a table.
MoveIt 2 can plan and execute for the left arm, the right arm, or both arms
together. Both-arm plans keep the arms clear of each other along the whole motion.

This model supports less than the Dobot models. See
[What is not supported yet](#what-is-not-supported-yet).

## Names

| Thing | Name |
|-------|------|
| Model | `MANIPULATOR_MODEL=indy7_bimanual` |
| Planning groups | `left_arm`, `right_arm`, `both_arms` |
| Named states (every group) | `zero`, `ready` |
| Joints | `left_arm_joint0` … `left_arm_joint5`, `right_arm_joint0` … `right_arm_joint5` |
| Tool flange frames | `left_arm_tcp`, `right_arm_tcp` |
| Planning frame | `world_manipulator` |
| Controllers | `/left_arm_controller/follow_joint_trajectory`, `/right_arm_controller/follow_joint_trajectory` |

`world_manipulator` is at the centre of the cell base on the floor, Z up. The
cell faces −Y and the left arm is the one at +X. The table top is at z = 0.8 m,
and the `table` frame sits at its centre. `ready` holds each flange 0.25 m above
the table, pointing straight down.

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
Opens RViz with a slider for each of the 12 joints. Zoom out to see the arms.
The saved camera view is set for the smaller Dobot arms.
```
mros env MANIPULATOR_MODEL=indy7_bimanual ros2 launch movensys_manipulator_description movensys_manipulator_rviz.launch.py
```

### Step 2: Run the simulator bridge with joint-state loopback
No simulator is connected to this model yet. `loopback:=true` publishes the
commanded joint positions as `/joint_states`, so MoveIt can run on its own.
```
mros env MANIPULATOR_MODEL=indy7_bimanual ros2 launch movensys_manipulator_moveit_config sim_bridge.launch.py loopback:=true
```
This starts one bridge per arm, `sim_bridge_left` and `sim_bridge_right`.
Both arms start at `zero`.

### Step 3: Launch MoveIt2's OMPL
```
mros env MANIPULATOR_MODEL=indy7_bimanual ros2 launch movensys_manipulator_moveit_config moveit.launch.py use_sim_time:=false
```
RViz opens with `both_arms` selected and, as in Step 1, needs zooming out. In
the MotionPlanning panel, choose a planning group, set the goal either by
picking `ready` under Goal State or by dragging the marker at the flange, then
press **Plan & Execute**. With `both_arms` there is one marker per arm.

## What is not supported yet

- **Simulators.** There is no Isaac Sim scene with a ROS 2 bridge for this cell
  yet, and there are no Gazebo files. To connect a simulator, it has to publish
  all 12 joints on `/joint_states` under the names above and apply the
  `sensor_msgs/JointState` position commands on `/joint_command` by joint name.
  Each command message carries the six joints of one arm.
- **`moveit2_api` and MoveIt Servo.** Both drive a single arm group, so
  `moveit.launch.py` does not start them for this model. This also rules out
  the keyboard, hand and Quest teleoperation and the `/wmx/moveit2/*` services.
- **The demos** (trajectory test, coverage pose, AprilTag, Nvblox, YOLO) and
  Isaac cuMotion.
- **Grippers.** Each arm ends at its bare flange.
- **The real robot.**

## Where the numbers come from

- Arm kinematics, inertias, limits and meshes: Neuromeka's `indy-ros2`
  repository. See
  [`assets/README.md`](../movensys_manipulator_description/urdf/indy7_bimanual/assets/README.md).
- Arm mount poses and the table and column dimensions: the cell CAD, as built
  into the Isaac Sim cell asset. The table and column are boxes, not CAD meshes.
- Collision pairs that are skipped: generated with MoveIt's `collisions_updater`.
  See the comment in `movensys_manipulator.srdf`.
