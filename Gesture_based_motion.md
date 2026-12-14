# Simulation Mode

# With sim wmx parameters
```
sudo --preserve-env=PATH \
     --preserve-env=AMENT_PREFIX_PATH \
     --preserve-env=COLCON_PREFIX_PATH \
     --preserve-env=PYTHONPATH \
     --preserve-env=LD_LIBRARY_PATH \
     --preserve-env=ROS_DISTRO \
     --preserve-env=ROS_VERSION \mros ros2 launch movensys_manipulator_moveit_config hand_servo_teleop.launch.py use_sim_time:=false
     --preserve-env=ROS_PYTHON_VERSION \
     --preserve-env=ROS_DOMAIN_ID \
     --preserve-env=RMW_IMPLEMENTATION \
     bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && source $HOME/workspaces/movensys_ws/install/setup.bash && \
     ros2 launch wmx_r2_package wmx_r2_synustech_manipulator.launch.py use_sim_time:=false use_api_buffer:=false \
     wmx_param_file:=$HOME/workspaces/movensys_ws/install/wmx_r2_package/share/wmx_r2_package/config/synustech_wmx_parameters_sim.xml"
```
# terminals 1-3 — Phase 1 stack
mros ros2 launch movensys_manipulator_description gazebo_trajectory_simulation.launch.py
mros ros2 launch movensys_manipulator_moveit_config moveit.launch.py use_sim_time:=true rsp:=false
mros ros2 launch movensys_manipulator_moveit_config sim_bridge.launch.py use_sim_time:=true

# terminal 4
mros ros2 launch movensys_manipulator_moveit_config hand_servo_teleop.launch.py use_sim_time:=true

# terminal 5
.venv/bin/python -m perception.ros_node --replay pinch.csv --loop \mros ros2 launch movensys_manipulator_description gazebo_trajectory_real.launch.py
  --ros-args -p use_sim_time:=true

.venv/bin/python -m perception.ros_node --display --ros-args -p use_sim_time:=true


# terminal 6
ho

ros2 param get /hand_servo_teleop quest_axis_map      # expect "z,-x,-y"
ros2 topic hz /serv


mros ros2 launch movensys_manipulator_moveit_config moveit.launch.py use_sim_time:=true rsp:=false


_node/pose_target_cmds            # read the min field, expect 0.020 s
ros2 topic echo /servo_node/status                    # expect 0
ros2 topic echo /hand_state                           # should alternate IDLE / ENGAGED with the recording


# Orientation related
ros2 param set /hand_servo_teleop motion_mode rotation
ros2 param set /hand_servo_teleop orientation_scale 0.5
ros2 param set /hand_servo_teleop motion_mode pitch
ros2 param set /hand_servo_teleop motion_mode roll

# Translation related
ros2 param set /hand_servo_teleop motion_mode translation
ros2 param set /hand_servo_teleop position_scale 0.5

# Full Motion
ros2 param set /hand_servo_teleop motion_mode full
ros2 param set /hand_servo_teleop orientation_scale 0.2
ros2 param set /hand_servo_teleop position_scale 0.5





# Real Robot
# terminal 1 — real robot driver (replaces sim_bridge). Needs root, see wmx-r2/doc/launch_dobot_cr3a_manipulator.md
sudo --preserve-env=PATH \
     --preserve-env=AMENT_PREFIX_PATH \
     --preserve-env=COLCON_PREFIX_PATH \
     --preserve-env=PYTHONPATH \
     --preserve-env=LD_LIBRARY_PATH \
     --preserve-env=ROS_DISTRO \
     --preserve-env=ROS_VERSION \
     --preserve-env=ROS_PYTHON_VERSION \
     --preserve-env=ROS_DOMAIN_ID \
     --preserve-env=RMW_IMPLEMENTATION \
     bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && source $HOME/workspaces/movensys_ws/install/setup.bash && \
     ros2 launch wmx_r2_package wmx_r2_synustech_manipulator.launch.py use_sim_time:=false use_api_buffer:=true"

# terminal 2 — MoveIt. use_sim_time defaults to false, so drop it.
mros ros2 launch movensys_manipulator_moveit_config moveit.launch.py 

# terminal 3 — hand teleop. Default here is TRUE, so you must pass false explicitly.
mros ros2 launch movensys_manipulator_moveit_config hand_servo_teleop.launch.py use_sim_time:=false

# terminal 4 — perception, same domain/RMW as the manipulator container
cd /home/mvsk/workspaces/gen_ai_robot_arm_teaching
.venv/bin/python -m perception.ros_node --display                     

# Termina 5 to save teaching points in a json file
cd ~/workspaces/teaching_point_server
sudo ./teaching_point_server --port 8090 --file points.jsonl

```

