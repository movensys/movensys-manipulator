// Copyright 2026 Movensys Corporation.
// Licensed under the MIT License. See LICENSE.txt for details.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "control_msgs/action/follow_joint_trajectory.hpp"
#include "control_msgs/msg/joint_jog.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/bool.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_srvs/srv/set_bool.hpp"
#include "trajectory_msgs/msg/joint_trajectory.hpp"
#include "trajectory_msgs/msg/joint_trajectory_point.hpp"

using FollowJT = control_msgs::action::FollowJointTrajectory;
using GoalHandleFJT = rclcpp_action::ServerGoalHandle<FollowJT>;
using namespace std::chrono_literals;

struct ScopeExit
{
  std::function<void()> fn;
  ~ScopeExit() {fn();}
};

class SimBridge : public rclcpp::Node
{
public:
  SimBridge();

private:
  void cbJointStates(const sensor_msgs::msg::JointState::SharedPtr msg);
  void cbServoCommand(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg);


  void publishJointCommand(
    const std::vector<double> & arm_positions,
    const std::vector<double> & arm_velocities);

  std::vector<double> currentArmPositions() const;

  void resetServo();
  void publishExecActive(bool active);

  void setGripper(
    const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
    std::shared_ptr<std_srvs::srv::SetBool::Response> response);
  void cbGripperPosition(const std_msgs::msg::Float64::SharedPtr msg);
  std::vector<double> armPositionsToHold();

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const FollowJT::Goal> goal);
  rclcpp_action::CancelResponse handle_cancel(const std::shared_ptr<GoalHandleFJT> goal_handle);
  void handle_accepted(const std::shared_ptr<GoalHandleFJT> goal_handle);
  void execute(const std::shared_ptr<GoalHandleFJT> goal_handle);

  std::vector<std::string> joint_names_;
  std::vector<std::string> gripper_joint_names_;

  // Written by the gripper callbacks and read by the thread that runs a trajectory.
  std::atomic<double> gripper_state_{0.0};
  double gripper_open_ = 0.0;
  double gripper_close_ = 0.0;
  sensor_msgs::msg::JointState last_joint_state_;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_isaacsim_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr pub_gazebo_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr sub_joint_state_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr set_gripper_srv_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr sub_gripper_position_;

  // The arm positions that were commanded last and when Servo last sent some, for a gripper
  // that moves while the arm rests.
  std::mutex last_arm_command_mutex_;
  std::vector<double> last_arm_command_;
  std::atomic<int64_t> last_servo_command_ns_{0};
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr sub_servo_;
  rclcpp_action::Server<FollowJT>::SharedPtr action_server_;

  std::atomic<bool> in_execution_{false};
  rclcpp::Publisher<control_msgs::msg::JointJog>::SharedPtr pub_servo_reset_;

  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_exec_active_;
};


SimBridge::SimBridge()
: Node("sim_bridge")
{
  this->declare_parameter(
    "joint_names",
    std::vector<std::string>{"j1", "j2", "j3", "j4", "j5", "j6"});
  this->declare_parameter("gripper_joint_names", std::vector<std::string>{});
  this->declare_parameter("gripper_open", 0.000);
  this->declare_parameter("gripper_close", 0.000);
  this->declare_parameter("gazebo_command_topic", "/gazebo_position_controller/commands");
  this->declare_parameter("isaacsim_command_topic", "/joint_command");
  this->declare_parameter("joint_states_topic", "/joint_states_topic/no_topic");
  this->declare_parameter("set_gripper_service", "/set_gripper_service/no_topic");
  this->declare_parameter("action_name", "/action_name/no_action");
  this->declare_parameter("servo_command_topic", "/servo_command_topic/no_topic");
  // The Servo node that drives this bridge's joints, and the flag that tells its teleop nodes
  // that a planned trajectory is running. A model with one bridge per arm gives each bridge
  // its own, so that a plan for one arm leaves the teleoperation of the other alone.
  this->declare_parameter("servo_reset_topic", "/servo_node/delta_joint_cmds");
  this->declare_parameter("execution_active_topic", "/moveit2_trajectory/execution_active");
  // Where the gripper is told how far to close: std_msgs/Float64, 0 is open, 1 is closed and
  // anything between is in proportion. Empty leaves the gripper to the service alone.
  this->declare_parameter("gripper_position_topic", "");

  joint_names_ = this->get_parameter("joint_names").as_string_array();
  gripper_joint_names_ = this->get_parameter("gripper_joint_names").as_string_array();
  gripper_open_ = this->get_parameter("gripper_open").as_double();
  gripper_close_ = this->get_parameter("gripper_close").as_double();
  const auto gazebo_command_topic = this->get_parameter("gazebo_command_topic").as_string();
  const auto isaacsim_command_topic = this->get_parameter("isaacsim_command_topic").as_string();
  const auto joint_states_topic = this->get_parameter("joint_states_topic").as_string();
  const auto set_gripper_service = this->get_parameter("set_gripper_service").as_string();
  const auto action_name = this->get_parameter("action_name").as_string();
  const auto servo_command_topic = this->get_parameter("servo_command_topic").as_string();
  const auto servo_reset_topic = this->get_parameter("servo_reset_topic").as_string();
  const auto execution_active_topic = this->get_parameter("execution_active_topic").as_string();
  const auto gripper_position_topic = this->get_parameter("gripper_position_topic").as_string();

  gripper_state_ = gripper_open_;

  pub_isaacsim_ = this->create_publisher<sensor_msgs::msg::JointState>(
    isaacsim_command_topic, 10);
  pub_gazebo_ = this->create_publisher<std_msgs::msg::Float64MultiArray>(
    gazebo_command_topic, 10);

  sub_joint_state_ = this->create_subscription<sensor_msgs::msg::JointState>(
    joint_states_topic, 10,
    std::bind(&SimBridge::cbJointStates, this, std::placeholders::_1));

  set_gripper_srv_ = this->create_service<std_srvs::srv::SetBool>(
    set_gripper_service,
    std::bind(
      &SimBridge::setGripper, this,
      std::placeholders::_1, std::placeholders::_2));

  if (!gripper_position_topic.empty()) {
    sub_gripper_position_ = this->create_subscription<std_msgs::msg::Float64>(
      gripper_position_topic, 10,
      std::bind(&SimBridge::cbGripperPosition, this, std::placeholders::_1));
  }

  action_server_ = rclcpp_action::create_server<FollowJT>(
    this,
    action_name,
    std::bind(
      &SimBridge::handle_goal, this,
      std::placeholders::_1, std::placeholders::_2),
    std::bind(&SimBridge::handle_cancel, this, std::placeholders::_1),
    std::bind(&SimBridge::handle_accepted, this, std::placeholders::_1));

  sub_servo_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
    servo_command_topic, 10,
    std::bind(&SimBridge::cbServoCommand, this, std::placeholders::_1));

  pub_servo_reset_ = this->create_publisher<control_msgs::msg::JointJog>(
    servo_reset_topic, 10);

  pub_exec_active_ = this->create_publisher<std_msgs::msg::Bool>(
    execution_active_topic, rclcpp::QoS(1).transient_local());
  publishExecActive(false);

  RCLCPP_INFO(
    this->get_logger(),
    "sim_bridge is ready (arm joints: %zu, gripper joints: %zu)",
    joint_names_.size(), gripper_joint_names_.size());
  RCLCPP_INFO(
    this->get_logger(), "Commanding Isaac Sim on '%s' and Gazebo on '%s'",
    isaacsim_command_topic.c_str(), gazebo_command_topic.c_str());
}

void SimBridge::cbJointStates(const sensor_msgs::msg::JointState::SharedPtr msg)
{
  last_joint_state_ = *msg;
}

std::vector<double> SimBridge::currentArmPositions() const
{
  std::vector<double> positions(joint_names_.size(), 0.0);

  for (size_t i = 0; i < joint_names_.size(); ++i) {
    auto it = std::find(
      last_joint_state_.name.begin(), last_joint_state_.name.end(), joint_names_[i]);
    if (it == last_joint_state_.name.end()) {
      continue;
    }
    const size_t idx = std::distance(last_joint_state_.name.begin(), it);
    if (idx < last_joint_state_.position.size()) {
      positions[i] = last_joint_state_.position[idx];
    }
  }

  return positions;
}

void SimBridge::publishJointCommand(
  const std::vector<double> & arm_positions,
  const std::vector<double> & arm_velocities)
{
  const size_t n_arm = joint_names_.size();
  const size_t n_total = n_arm + gripper_joint_names_.size();

  std::vector<double> positions = currentArmPositions();
  std::copy_n(arm_positions.begin(), std::min(arm_positions.size(), n_arm), positions.begin());
  if (arm_positions.size() < n_arm) {
    RCLCPP_WARN_ONCE(
      this->get_logger(),
      "Command carries %zu of %zu arm joints; holding the rest at their current pose",
      arm_positions.size(), n_arm);
  }

  std::vector<double> velocities(n_arm, 0.0);
  std::copy_n(arm_velocities.begin(), std::min(arm_velocities.size(), n_arm), velocities.begin());

  {
    std::lock_guard<std::mutex> lock(last_arm_command_mutex_);
    last_arm_command_ = positions;
  }

  positions.resize(n_total, gripper_state_.load());
  velocities.resize(n_total, 0.0);

  sensor_msgs::msg::JointState joint_command;
  joint_command.name = joint_names_;
  joint_command.name.insert(
    joint_command.name.end(),
    gripper_joint_names_.begin(), gripper_joint_names_.end());
  joint_command.position = positions;
  joint_command.velocity = velocities;
  joint_command.header.stamp = this->get_clock()->now();
  pub_isaacsim_->publish(joint_command);

  std_msgs::msg::Float64MultiArray motor_data;
  motor_data.data.assign(positions.begin(), positions.end());
  pub_gazebo_->publish(motor_data);
}

void SimBridge::cbServoCommand(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg)
{
  if (msg->points.empty() || in_execution_.load()) {
    return;
  }
  const auto & pt = msg->points.back();
  last_servo_command_ns_ = std::chrono::steady_clock::now().time_since_epoch().count();
  publishJointCommand(pt.positions, pt.velocities);
}

void SimBridge::resetServo()
{
  control_msgs::msg::JointJog jog;
  jog.header.stamp = this->get_clock()->now();
  jog.joint_names = joint_names_;
  jog.velocities.assign(joint_names_.size(), 0.0);
  pub_servo_reset_->publish(jog);
}

void SimBridge::publishExecActive(bool active)
{
  std_msgs::msg::Bool msg;
  msg.data = active;
  pub_exec_active_->publish(msg);
}

void SimBridge::setGripper(
  const std::shared_ptr<std_srvs::srv::SetBool::Request> request,
  std::shared_ptr<std_srvs::srv::SetBool::Response> response)
{
  gripper_state_ = request->data ? gripper_close_ : gripper_open_;
  response->success = true;

  const auto positions = currentArmPositions();
  publishJointCommand(positions, std::vector<double>(positions.size(), 0.0));

  RCLCPP_INFO(this->get_logger(), "Gripper: %s", request->data ? "close" : "open");
}

// The arm positions to send along with a gripper command while the arm rests: the ones that
// were commanded last, so that the arm is not told to stay where gravity has let it sink. If
// the arm is somewhere else, as after the simulation was reset, it stays where it is.
std::vector<double> SimBridge::armPositionsToHold()
{
  constexpr double kSameSpot = 0.05;  // rad
  const auto current = currentArmPositions();
  std::lock_guard<std::mutex> lock(last_arm_command_mutex_);
  if (last_arm_command_.size() != current.size()) {
    return current;
  }
  for (size_t i = 0; i < current.size(); ++i) {
    if (std::abs(last_arm_command_[i] - current[i]) > kSameSpot) {
      return current;
    }
  }
  return last_arm_command_;
}

void SimBridge::cbGripperPosition(const std_msgs::msg::Float64::SharedPtr msg)
{
  if (!std::isfinite(msg->data)) {
    return;
  }
  const double closed = std::clamp(msg->data, 0.0, 1.0);
  gripper_state_ = gripper_open_ + closed * (gripper_close_ - gripper_open_);

  // A trajectory and a stream of Servo commands carry the gripper with their next arm
  // command, which comes within tens of milliseconds. A command from here would only get
  // in their way.
  constexpr int64_t kServoStreams = 200'000'000;  // ns
  const int64_t now = std::chrono::steady_clock::now().time_since_epoch().count();
  if (in_execution_.load() || now - last_servo_command_ns_.load() < kServoStreams) {
    return;
  }
  const auto positions = armPositionsToHold();
  publishJointCommand(positions, std::vector<double>(positions.size(), 0.0));
}

rclcpp_action::GoalResponse SimBridge::handle_goal(
  const rclcpp_action::GoalUUID &,
  std::shared_ptr<const FollowJT::Goal> goal)
{
  (void)goal;
  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse SimBridge::handle_cancel(
  const std::shared_ptr<GoalHandleFJT> /*goal_handle*/)
{
  return rclcpp_action::CancelResponse::ACCEPT;
}

void SimBridge::handle_accepted(const std::shared_ptr<GoalHandleFJT> goal_handle)
{
  std::thread(&SimBridge::execute, this, goal_handle).detach();
}

void SimBridge::execute(const std::shared_ptr<GoalHandleFJT> goal_handle)
{
  in_execution_ = true;
  publishExecActive(true);

  ScopeExit on_exit{[this]() {
      in_execution_ = false;
      publishExecActive(false);
      resetServo();
    }};
  const auto & traj = goal_handle->get_goal()->trajectory;

  RCLCPP_INFO(
    this->get_logger(),
    "Received trajectory goal with %zu points", traj.points.size());

  // Log joint names
  std::ostringstream jn;
  for (size_t i = 0; i < traj.joint_names.size(); ++i) {
    if (i) {
      jn << ", ";
    }
    jn << traj.joint_names[i];
  }
  RCLCPP_INFO(this->get_logger(), "Joint names: [%s]", jn.str().c_str());

  // Log trajectory points
  for (size_t i = 0; i < traj.points.size(); ++i) {
    const auto & pt = traj.points[i];
    std::ostringstream pos, vel, acc;
    for (size_t k = 0; k < pt.positions.size(); ++k) {
      if (k) {pos << ", ";}
      pos << pt.positions[k];
    }
    for (size_t k = 0; k < pt.velocities.size(); ++k) {
      if (k) {vel << ", ";}
      vel << pt.velocities[k];
    }
    for (size_t k = 0; k < pt.accelerations.size(); ++k) {
      if (k) {acc << ", ";}
      acc << pt.accelerations[k];
    }
    RCLCPP_INFO(
      this->get_logger(),
      "Point %zu: pos=[%s] vel=[%s] acc=[%s] t=%ds %uns",
      i, pos.str().c_str(), vel.str().c_str(), acc.str().c_str(),
      pt.time_from_start.sec, pt.time_from_start.nanosec);

    if (i != 0) {
      rclcpp::Duration dt = rclcpp::Duration(traj.points[i].time_from_start) -
        rclcpp::Duration(traj.points[i - 1].time_from_start);
      RCLCPP_INFO(this->get_logger(), "Time interval: %.4f s", dt.seconds());
    }
  }

  // Execute trajectory
  for (size_t i = 0; i < traj.points.size(); ++i) {
    const auto & pt = traj.points[i];
    publishJointCommand(pt.positions, pt.velocities);

    if (i + 1 < traj.points.size()) {
      rclcpp::Duration dt = rclcpp::Duration(traj.points[i + 1].time_from_start) -
        rclcpp::Duration(traj.points[i].time_from_start);
      std::this_thread::sleep_for(std::chrono::nanoseconds(dt.nanoseconds()));
    }
  }

  auto result = std::make_shared<FollowJT::Result>();
  result->error_code = 0;
  goal_handle->succeed(result);
  // on_exit re-enables servo and signals execution end (see ScopeExit above).
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SimBridge>());
  rclcpp::shutdown();
  return 0;
}
