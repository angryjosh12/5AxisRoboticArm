#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <string>
#include <thread>

#include <geometry_msgs/msg/point.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <moveit_msgs/msg/constraints.hpp>
#include <moveit_msgs/msg/joint_constraint.hpp>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <trajectory_msgs/msg/joint_trajectory.hpp>

class ArmBrainNode : public rclcpp::Node {
public:
  ArmBrainNode() : Node("arm_brain_node"), is_moving_(false) {
    target_sub_ = this->create_subscription<geometry_msgs::msg::Point>(
      "/vision/target_coordinate", 10,
      std::bind(&ArmBrainNode::target_callback, this, std::placeholders::_1));

    roll_pub_ = this->create_publisher<trajectory_msgs::msg::JointTrajectory>(
      "/roll_controller/joint_trajectory", 10);
  }

  void init_moveit() {
    move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), "arm");
    gripper_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(shared_from_this(), "gripper");
    planning_scene_interface_ = std::make_shared<moveit::planning_interface::PlanningSceneInterface>();

    move_group_->setMaxVelocityScalingFactor(1.0);
    move_group_->setMaxAccelerationScalingFactor(1.0);

    // Prevent floor/desk collisions
    add_ground_plane();

    RCLCPP_INFO(this->get_logger(), "Waiting for hardware driver to initialize...");
    std::this_thread::sleep_for(std::chrono::seconds(3));

    // Initial home routine
    home_robot();
  }

private:
  void add_ground_plane() {
    moveit_msgs::msg::CollisionObject floor_object;
    floor_object.header.frame_id = move_group_->getPlanningFrame();
    floor_object.id = "virtual_floor";

    shape_msgs::msg::SolidPrimitive primitive;
    primitive.type = shape_msgs::msg::SolidPrimitive::BOX;
    primitive.dimensions = {2.0, 2.0, 0.04};

    geometry_msgs::msg::Pose floor_pose;
    floor_pose.orientation.w = 1.0;
    floor_pose.position.z = -0.025;

    floor_object.primitives.push_back(primitive);
    floor_object.primitive_poses.push_back(floor_pose);
    floor_object.operation = floor_object.ADD;

    planning_scene_interface_->applyCollisionObjects({floor_object});
  }

  void send_roll(double rad) {
    trajectory_msgs::msg::JointTrajectory msg;
    msg.joint_names = {"rollJoint"};
    trajectory_msgs::msg::JointTrajectoryPoint pt;
    pt.positions = {rad};
    pt.time_from_start = rclcpp::Duration::from_seconds(1.2);
    msg.points.push_back(pt);
    roll_pub_->publish(msg);
  }

  void home_robot() {
    RCLCPP_INFO(this->get_logger(), "Moving arm to home position");

    // Move arm links home
    move_group_->setJointValueTarget(std::map<std::string, double>{
      {"turntableJoint", 0.0}, 
      {"lowerArmJoint", 0.0}, 
      {"upperArmJoint", 0.0}, 
      {"pitchJoint", 0.0}
    });
    move_group_->move();

    // Reset roll orientation
    send_roll(0.0);
    std::this_thread::sleep_for(std::chrono::milliseconds(1300));

    // Reset gripper
    gripper_group_->setJointValueTarget("gear1Joint", 0.0);
    gripper_group_->move();

    RCLCPP_INFO(this->get_logger(), "Arm homing complete");
  }

  void target_callback(const geometry_msgs::msg::Point::SharedPtr msg) {
    if (is_moving_.exchange(true)) {
      RCLCPP_WARN(this->get_logger(), "Motion sequence in progress. Target ignored.");
      return;
    }

    double tx = msg->x, ty = msg->y, tz = msg->z + 0.01;

    std::thread([this, tx, ty, tz]() {
      RCLCPP_INFO(this->get_logger(), "Executing pick and place for X: %.2f, Y: %.2f, Z: %.2f", tx, ty, tz);

      // Open gripper
      gripper_group_->setJointValueTarget("gear1Joint", 0.6);
      gripper_group_->move();

      // Adjust roll joint angle
      send_roll(-3.14159);
      std::this_thread::sleep_for(std::chrono::milliseconds(1400));

      // Constraint for lower arm joint
      moveit_msgs::msg::Constraints constraints;
      moveit_msgs::msg::JointConstraint shoulder_constraint;
      shoulder_constraint.joint_name = "lowerArmJoint"; 
      shoulder_constraint.position = 0.785; 
      shoulder_constraint.tolerance_above = 0.79; 
      shoulder_constraint.tolerance_below = 0.79; 
      shoulder_constraint.weight = 1.0;
      constraints.joint_constraints.push_back(shoulder_constraint);

      move_group_->setPathConstraints(constraints);

      // Approach and descend
      move_group_->setPositionTarget(tx, ty, tz + 0.08); 
      move_group_->move();

      move_group_->setPositionTarget(tx, ty, tz); 
      move_group_->move();

      // Close gripper
      gripper_group_->setJointValueTarget("gear1Joint", -0.12);
      gripper_group_->move();

      // Lift and traverse to drop location
      move_group_->setPositionTarget(tx, ty, tz + 0.08); 
      move_group_->move();

      move_group_->setPositionTarget(0.3, 0.0, 0.08); 
      move_group_->move();

      move_group_->setPositionTarget(0.3, 0.0, 0.03); 
      move_group_->move();

      move_group_->clearPathConstraints();

      // Release target
      gripper_group_->setJointValueTarget("gear1Joint", 0.6);
      gripper_group_->move();

      // Return home
      home_robot();

      is_moving_.store(false);
      RCLCPP_INFO(this->get_logger(), "Pick and place sequence finished");
    }).detach();
  }

  std::atomic<bool> is_moving_;
  rclcpp::Subscription<geometry_msgs::msg::Point>::SharedPtr target_sub_;
  rclcpp::Publisher<trajectory_msgs::msg::JointTrajectory>::SharedPtr roll_pub_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> gripper_group_;
  std::shared_ptr<moveit::planning_interface::PlanningSceneInterface> planning_scene_interface_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ArmBrainNode>();
  node->init_moveit();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}