#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/bool.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

class TrajectoryConverterNode : public rclcpp::Node {
public:
  using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;
  using GoalHandleFollowJointTrajectory = rclcpp_action::ServerGoalHandle<FollowJointTrajectory>;

  TrajectoryConverterNode() : Node("trajectory_converter_node") {
    joint_name_to_id_ = {
      {"turntableJoint", 1}, {"lowerArmJoint", 2}, {"upperArmJoint", 3},
      {"pitchJoint", 4},     {"rollJoint", 5},     {"gear1Joint", 6}
    };

    cmd_pub_ = this->create_publisher<std_msgs::msg::String>("/esp32_cmd", 10);

    // Subscriptions
    roll_sub_ = this->create_subscription<trajectory_msgs::msg::JointTrajectory>(
      "/roll_controller/joint_trajectory", 10, 
      std::bind(&TrajectoryConverterNode::rollCallback, this, std::placeholders::_1));

    gui_sub_ = this->create_subscription<sensor_msgs::msg::JointState>(
      "/gui_joint_commands", 10,
      std::bind(&TrajectoryConverterNode::guiCallback, this, std::placeholders::_1));

    safety_sub_ = this->create_subscription<std_msgs::msg::Bool>(
      "/safety_override", 10,
      std::bind(&TrajectoryConverterNode::safetyCallback, this, std::placeholders::_1));

    // Action Servers
    arm_action_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
      this,
      "arm_controller/follow_joint_trajectory",
      std::bind(&TrajectoryConverterNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&TrajectoryConverterNode::handleCancel, this, std::placeholders::_1),
      std::bind(&TrajectoryConverterNode::handleAcceptedArm, this, std::placeholders::_1));

    gripper_action_server_ = rclcpp_action::create_server<FollowJointTrajectory>(
      this,
      "gripper_controller/follow_joint_trajectory",
      std::bind(&TrajectoryConverterNode::handleGoal, this, std::placeholders::_1, std::placeholders::_2),
      std::bind(&TrajectoryConverterNode::handleCancel, this, std::placeholders::_1),
      std::bind(&TrajectoryConverterNode::handleAcceptedGripper, this, std::placeholders::_1));

    RCLCPP_INFO(this->get_logger(), "Trajectory converter node initialized");
  }

private:
  const double TICKS_PER_RAD = 4096.0 / (2.0 * M_PI);
  const std::array<int, 6> HOME_TICKS = {2050, 2083, 2049, 1982, 1992, 1901};
  const std::array<int, 6> JOINT_DIRECTIONS = {-1, 1, 1, 1, -1, -1};

  std::unordered_map<std::string, int> joint_name_to_id_;
  bool safety_active_ = false;

  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr cmd_pub_;
  rclcpp::Subscription<trajectory_msgs::msg::JointTrajectory>::SharedPtr roll_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr gui_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr safety_sub_;

  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr arm_action_server_;
  rclcpp_action::Server<FollowJointTrajectory>::SharedPtr gripper_action_server_;

  // Format and send command string to ESP32
  void sendJointCmd(int joint_id, int ticks, int move_time_ms) {
    auto cmd_msg = std_msgs::msg::String();
    // Format: "ID:TICKS:MOVE_TIME_MS:ACCEL"
    cmd_msg.data = std::to_string(joint_id) + ":" + std::to_string(ticks) + ":" + std::to_string(move_time_ms) + ":50";
    cmd_pub_->publish(cmd_msg);
  }

  void safetyCallback(const std_msgs::msg::Bool::SharedPtr msg) {
    safety_active_ = msg->data;
  }

  // Handle manual GUI controls
  void guiCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (safety_active_) return;
    for (size_t i = 0; i < msg->name.size() && i < msg->position.size(); ++i) {
      auto it = joint_name_to_id_.find(msg->name[i]);
      if (it != joint_name_to_id_.end()) {
        int idx = it->second - 1;
        int ticks = HOME_TICKS[idx] + static_cast<int>(JOINT_DIRECTIONS[idx] * msg->position[i] * TICKS_PER_RAD);
        sendJointCmd(it->second, std::clamp(ticks, 0, 4095), 100);
      }
    }
  }

  // Handle direct roll joint commands
  void rollCallback(const trajectory_msgs::msg::JointTrajectory::SharedPtr msg) {
    if (safety_active_ || msg->points.empty()) return;
    
    auto it = joint_name_to_id_.find("rollJoint");
    if (it != joint_name_to_id_.end()) {
      int idx = it->second - 1;
      double pos = msg->points.back().positions[0];
      int ticks = HOME_TICKS[idx] + static_cast<int>(JOINT_DIRECTIONS[idx] * pos * TICKS_PER_RAD);
      
      double duration = rclcpp::Duration(msg->points.back().time_from_start).seconds();
      int move_ms = (duration > 0.1) ? static_cast<int>(duration * 1000) : 800;

      sendJointCmd(it->second, std::clamp(ticks, 0, 4095), move_ms);
    }
  }

  // Action server goal callbacks
  rclcpp_action::GoalResponse handleGoal(const rclcpp_action::GoalUUID &, std::shared_ptr<const FollowJointTrajectory::Goal>) {
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handleCancel(const std::shared_ptr<GoalHandleFollowJointTrajectory>) {
    return rclcpp_action::CancelResponse::ACCEPT;
  }

  // Execute main arm trajectories
  void handleAcceptedArm(const std::shared_ptr<GoalHandleFollowJointTrajectory> goal_handle) {
    if (safety_active_) {
      goal_handle->abort(std::make_shared<FollowJointTrajectory::Result>());
      return;
    }

    const auto goal = goal_handle->get_goal();
    if (goal->trajectory.points.empty()) return;

    // Send the final point of the trajectory directly to the motors
    const auto& final_pt = goal->trajectory.points.back();
    double duration = rclcpp::Duration(final_pt.time_from_start).seconds();
    int move_ms = std::max(200, static_cast<int>(duration * 1000));

    for (size_t i = 0; i < goal->trajectory.joint_names.size(); ++i) {
      auto it = joint_name_to_id_.find(goal->trajectory.joint_names[i]);
      if (it != joint_name_to_id_.end()) {
        int joint_idx = it->second - 1;
        int ticks = HOME_TICKS[joint_idx] + static_cast<int>(JOINT_DIRECTIONS[joint_idx] * final_pt.positions[i] * TICKS_PER_RAD);
        sendJointCmd(it->second, std::clamp(ticks, 0, 4095), move_ms);
      }
    }

    // Wait for movement to finish before completing action
    std::thread([goal_handle, move_ms]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(move_ms + 150));
      auto result = std::make_shared<FollowJointTrajectory::Result>();
      result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
      goal_handle->succeed(result);
    }).detach();
  }

  // Execute gripper trajectory commands
  void handleAcceptedGripper(const std::shared_ptr<GoalHandleFollowJointTrajectory> goal_handle) {
    if (safety_active_) {
      goal_handle->abort(std::make_shared<FollowJointTrajectory::Result>());
      return;
    }

    const auto goal = goal_handle->get_goal();
    if (goal->trajectory.points.empty()) return;

    double pos = goal->trajectory.points.back().positions[0];
    int idx = 5; 
    int ticks = HOME_TICKS[idx] + static_cast<int>(JOINT_DIRECTIONS[idx] * pos * TICKS_PER_RAD);
    
    sendJointCmd(6, std::clamp(ticks, 0, 4095), 400);

    std::thread([goal_handle]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(450));
      auto result = std::make_shared<FollowJointTrajectory::Result>();
      result->error_code = FollowJointTrajectory::Result::SUCCESSFUL;
      goal_handle->succeed(result);
    }).detach();
  }
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TrajectoryConverterNode>());
  rclcpp::shutdown();
  return 0;
}