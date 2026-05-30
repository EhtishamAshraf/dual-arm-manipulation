/*
                                  Dual Panda Co Manipulation Demo

  This ROS 2 node demonstrates coordinated manipulation using two Panda arms with MoveIt 2 and two Panda grippers 
  controlled through FollowJointTrajectory action clients.

  Demo Flow:
  1. Open both Panda hands.
  2. Move both arms to grasp poses around the cooperative bar.
  3. Close both hands.
  4. Move the bar up, backward, forward, right, left, and down.
  5. Open both hands to release.
  6. Return both arms to their initial home poses.
*/

#include <chrono>
#include <future>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <control_msgs/action/follow_joint_trajectory.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <trajectory_msgs/msg/joint_trajectory_point.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>


using moveit::planning_interface::MoveGroupInterface;
using moveit::core::MoveItErrorCode;

using FollowJointTrajectory = control_msgs::action::FollowJointTrajectory;

static const rclcpp::Logger LOGGER = rclcpp::get_logger("dual_panda_bar_demo");

// This class inherits from rclcpp::Node, meaning it becomes a ROS 2 node.
class DualPandaBarDemo : public rclcpp::Node
{
public:
  DualPandaBarDemo()
  : Node(
      "dual_panda_bar_demo",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true))
  {
    left_hand_client_ = 
        rclcpp_action::create_client<FollowJointTrajectory>(this, "/left_hand_controller/follow_joint_trajectory");

    right_hand_client_ =
        rclcpp_action::create_client<FollowJointTrajectory>(this, "/right_hand_controller/follow_joint_trajectory");
  }

  void run()
  {
    static const std::string PLANNING_GROUP = "both_arms";

    // Create a smart shared pointer to a MoveGroupInterface object.
    move_group_ = std::make_shared<MoveGroupInterface>(shared_from_this(), PLANNING_GROUP);

    // MoveGroup planning parameters.
    move_group_->setPlanningTime(10.0);
    move_group_->setNumPlanningAttempts(10);
    move_group_->setMaxVelocityScalingFactor(0.10);
    move_group_->setMaxAccelerationScalingFactor(0.10);
    move_group_->setPlanningPipelineId("ompl");
    move_group_->setPlannerId("RRTConnectkConfigDefault");

    RCLCPP_INFO(LOGGER, "Starting dual Panda coordinated bar demo.");
    RCLCPP_INFO(LOGGER, "Planning frame: %s", move_group_->getPlanningFrame().c_str());

    // open/close gripper positions
    const double open_position = 0.04;
    const double grasp_position = 0.008;

    // Current poses are called "home" poses.
    const auto left_home = move_group_->getCurrentPose("left_panda_link8").pose;
    const auto right_home = move_group_->getCurrentPose("right_panda_link8").pose;

    print_pose(left_home, "Home left EEF pose");
    print_pose(right_home, "Home right EEF pose");

    // Keep the same orientation as the current home pose. Only change the position to the grasp position.
    geometry_msgs::msg::Pose left_grasp = left_home;
    geometry_msgs::msg::Pose right_grasp = right_home;

    left_grasp.position.x = 0.40;
    left_grasp.position.y = 0.00;
    left_grasp.position.z = 0.18;

    right_grasp.position.x = 0.87;
    right_grasp.position.y = 0.00;
    right_grasp.position.z = 0.18;

    // Co-Manipulation Steps:

    RCLCPP_INFO(LOGGER, "Opening both hands together.");
    if (!command_both_hands(open_position)) {
      RCLCPP_ERROR(LOGGER, "Failed to open both hands.");
      return;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(LOGGER, "Moving both arms to grasp poses.");
    if (!move_both_eef_to_poses(left_grasp, right_grasp, "grasp")) {
      RCLCPP_ERROR(LOGGER, "Failed to reach grasp poses.");
      return;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(LOGGER, "Closing both hands together around the bar.");
    if (!command_both_hands(grasp_position)) {
      RCLCPP_ERROR(LOGGER, "Failed to close both hands.");
      return;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(LOGGER, "Lifting bar with both arms.");
    if (!move_both_eef_delta(0.0, 0.0, 0.12, "lift")) {
      RCLCPP_ERROR(LOGGER, "Lift failed.");
      return;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(LOGGER, "Moving bar backward.");
    if (!move_both_eef_delta(-0.05, 0.0, 0.0, "backward_motion")) {
      RCLCPP_ERROR(LOGGER, "Backward motion failed.");
      return;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(LOGGER, "Moving bar forward.");
    if (!move_both_eef_delta(0.05, 0.0, 0.0, "forward_motion")) {
      RCLCPP_ERROR(LOGGER, "Forward motion failed.");
      return;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(LOGGER, "Moving bar right.");
    if (!move_both_eef_delta(0.0, -0.08, 0.0, "right_motion")) {
      RCLCPP_ERROR(LOGGER, "Right motion failed.");
      return;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(LOGGER, "Moving bar left.");
    if (!move_both_eef_delta(0.0, 0.08, 0.0, "left_motion")) {
      RCLCPP_ERROR(LOGGER, "Left motion failed.");
      return;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(LOGGER, "Lowering bar.");
    if (!move_both_eef_delta(0.0, 0.0, -0.12, "lower")) {
      RCLCPP_ERROR(LOGGER, "Lowering failed.");
      return;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(LOGGER, "Opening both hands to release.");
    if (!command_both_hands(open_position)) {
      RCLCPP_ERROR(LOGGER, "Failed to open both hands.");
      return;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(LOGGER, "Moving both arms to home poses.");
    if (!move_both_eef_to_poses(left_home, right_home, "home")) {
      RCLCPP_ERROR(LOGGER, "Failed to reach home poses.");
      return;
    }

    rclcpp::sleep_for(std::chrono::seconds(1));

    RCLCPP_INFO(LOGGER, "Dual Panda bar demo finished.");
  }

private:
  void print_pose(const geometry_msgs::msg::Pose & pose, const std::string & name)
  {
    RCLCPP_INFO(LOGGER, "%s: x=%.3f y=%.3f z=%.3f q=[%.3f %.3f %.3f %.3f]", name.c_str(),
      pose.position.x,
      pose.position.y,
      pose.position.z,
      pose.orientation.x,
      pose.orientation.y,
      pose.orientation.z,
      pose.orientation.w);
  }

  // Function to command both Panda grippers together.
  bool command_both_hands(double joint_position)
  {
    // wait for action server:
    if (!left_hand_client_->wait_for_action_server(std::chrono::seconds(5))) {
        RCLCPP_ERROR(LOGGER, "Left hand action server not available.");
        return false;
    }
    if (!right_hand_client_->wait_for_action_server(std::chrono::seconds(5))) {
        RCLCPP_ERROR(LOGGER, "Right hand action server not available.");
        return false;
    }

    // create a trajectory goal
    FollowJointTrajectory::Goal left_goal;
    left_goal.trajectory.joint_names = {"left_panda_finger_joint1"}; // the other finger will mimic it

    //create a trajectory point
    trajectory_msgs::msg::JointTrajectoryPoint left_point;
    left_point.positions = {joint_position};
    left_point.time_from_start.sec = 1;
    left_point.time_from_start.nanosec = 0;
    left_goal.trajectory.points.push_back(left_point);

    // same for right hand:
    FollowJointTrajectory::Goal right_goal;
    right_goal.trajectory.joint_names = {"right_panda_finger_joint1"};
    trajectory_msgs::msg::JointTrajectoryPoint right_point;
    right_point.positions = {joint_position};
    right_point.time_from_start.sec = 1;
    right_point.time_from_start.nanosec = 0;
    right_goal.trajectory.points.push_back(right_point);

    RCLCPP_INFO(LOGGER, "Sending both hand goals together. Target finger_joint1 = %.3f", joint_position);

    // Send the left and right hand goal: It only starts the goal request and returns a future.
    auto left_goal_future = left_hand_client_->async_send_goal(left_goal);
    auto right_goal_future = right_hand_client_->async_send_goal(right_goal);

    if (left_goal_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
        RCLCPP_ERROR(LOGGER, "Timed out sending left hand goal.");
        return false;
    }
    if (right_goal_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
        RCLCPP_ERROR(LOGGER, "Timed out sending right hand goal.");
        return false;
    }

    // Get the left and right goal handle from the future: The goal handle is like a ticket/id for this accepted action goal.
    auto left_goal_handle = left_goal_future.get();
    auto right_goal_handle = right_goal_future.get();

    if (!left_goal_handle) {
        RCLCPP_ERROR(LOGGER, "Left hand goal rejected.");
        return false;
    }
    if (!right_goal_handle) {
        RCLCPP_ERROR(LOGGER, "Right hand goal rejected.");
        return false;
    }

    // Ask the action server for the final result of this accepted goal: This waits for the actual gripper motion to finish.
    auto left_result_future = left_hand_client_->async_get_result(left_goal_handle);
    auto right_result_future = right_hand_client_->async_get_result(right_goal_handle);

    if (left_result_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_ERROR(LOGGER, "Timed out waiting for left hand result.");
      return false;
    }
    if (right_result_future.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
      RCLCPP_ERROR(LOGGER, "Timed out waiting for right hand result.");
      return false;
    }

    // Get the left and right hand action result:
    const auto left_result = left_result_future.get();
    const auto right_result = right_result_future.get();

    if (left_result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(LOGGER, "Left hand action failed.");
      return false;
    }
    if (right_result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_ERROR(LOGGER, "Right hand action failed.");
      return false;
    }

    RCLCPP_INFO(LOGGER, "Both hands reached target %.3f", joint_position);
    return true;
  }

  // Function to move both end-effectors to target poses using IK and joint-space planning:
 //  It solves IK separately for left and right arms, then combines the joint targets and executes one synchronized motion using the "both_arms" group.
  bool move_both_eef_to_poses(const geometry_msgs::msg::Pose &left_pose, const geometry_msgs::msg::Pose &right_pose,
    const std::string &motion_name)
  {
    RCLCPP_WARN(LOGGER, "Using RobotState IK joint-target version for %s", motion_name.c_str());

    move_group_->setStartStateToCurrentState(); // So that MoveIt can start planning from the current robot state.

    moveit::core::RobotStatePtr current_state = move_group_->getCurrentState(10.0); // Get the current full robot state from MoveIt.

    if (!current_state) {
      RCLCPP_ERROR(LOGGER, "Could not get current robot state.");
      return false;
    }

    // Get the MoveIt joint group for the left and right Panda arm:
    const moveit::core::JointModelGroup* left_jmg = current_state->getJointModelGroup("left_panda_arm");
    const moveit::core::JointModelGroup* right_jmg = current_state->getJointModelGroup("right_panda_arm");

    if (!left_jmg) {
      RCLCPP_ERROR(LOGGER, "Could not find JointModelGroup: left_panda_arm");
      return false;
    }
    if (!right_jmg) {
      RCLCPP_ERROR(LOGGER, "Could not find JointModelGroup: right_panda_arm");
      return false;
    }

     // Solve inverse kinematics for the left arm and right arm: This finds joint values that place left_panda_link8 at left_pose and same for right arm.
    const bool left_ik_ok = current_state->setFromIK(left_jmg, left_pose, "left_panda_link8", 2.0);
    if (!left_ik_ok) {
      RCLCPP_ERROR(LOGGER, "Left arm IK failed for %s", motion_name.c_str());
      return false;
    }
    current_state->update();

    const bool right_ik_ok = current_state->setFromIK(right_jmg, right_pose, "right_panda_link8", 2.0);
    if (!right_ik_ok) {
      RCLCPP_ERROR(LOGGER, "Right arm IK failed for %s", motion_name.c_str());
      return false;
    }
    current_state->update();

    std::map<std::string, double> joint_targets; // This map will store the final target joint values for both arms.
    
    std::vector<double> left_values; // Vector to store the solved left arm joint values.
    current_state->copyJointGroupPositions(left_jmg, left_values); // Copy the left arm IK result from current_state into left_values.

    const std::vector<std::string> & left_joint_names = left_jmg->getVariableNames(); // Get left arm joint names from the MoveIt group.

    // Adding each left arm joint name and value to the target map.
    for (std::size_t i = 0; i < left_joint_names.size(); ++i) {
      joint_targets[left_joint_names[i]] = left_values[i];
    }

    // same as left arm:
    std::vector<double> right_values;
    current_state->copyJointGroupPositions(right_jmg, right_values);

    const std::vector<std::string> & right_joint_names = right_jmg->getVariableNames();

    for (std::size_t i = 0; i < right_joint_names.size(); ++i) {
      joint_targets[right_joint_names[i]] = right_values[i];
    }

    move_group_->clearPoseTargets();
    move_group_->setStartStateToCurrentState();

    if (!move_group_->setJointValueTarget(joint_targets)) {
      RCLCPP_ERROR(LOGGER, "Failed to set joint value target for %s", motion_name.c_str());
      return false;
    }

    // Motion planning using Moveit:
    MoveGroupInterface::Plan plan;
    bool success = static_cast<bool>(move_group_->plan(plan));

    if (!success) {
      RCLCPP_ERROR(LOGGER, "Joint-space planning failed for %s", motion_name.c_str());
      return false;
    }

    RCLCPP_INFO(LOGGER, "Joint-space plan successful for %s, executing...", motion_name.c_str());

    auto result = move_group_->execute(plan);

    move_group_->clearPoseTargets();

    if (result != MoveItErrorCode::SUCCESS) {
      RCLCPP_ERROR(LOGGER, "Execution failed for %s", motion_name.c_str());
      return false;
    }

    RCLCPP_INFO(LOGGER, "%s completed successfully.", motion_name.c_str());
    return true;
  }

  // Function to move both end-effectors by the same world-frame delta.
  bool move_both_eef_delta(double dx, double dy, double dz, const std::string & motion_name)
  {
    const auto left_current = move_group_->getCurrentPose("left_panda_link8").pose;
    const auto right_current = move_group_->getCurrentPose("right_panda_link8").pose;

    auto left_target = left_current;
    auto right_target = right_current;

    // simply add the desired displacement to the current pose
    left_target.position.x += dx;
    left_target.position.y += dy;
    left_target.position.z += dz;

    right_target.position.x += dx;
    right_target.position.y += dy;
    right_target.position.z += dz;

    // Move both end-effectors to the calculated target poses: Internally, this solves IK for both arms and executes one synchronized motion.
    return move_both_eef_to_poses(left_target, right_target, motion_name);
  }

  std::shared_ptr<MoveGroupInterface> move_group_;

  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr left_hand_client_;
  rclcpp_action::Client<FollowJointTrajectory>::SharedPtr right_hand_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  // Creates an instance of the class 'DualPandaBarDemo' as a smart pointer.
  auto node = std::make_shared<DualPandaBarDemo>();

  // Creates a ROS 2 executor that will manage callbacks, action responses, MoveIt state updates, and controller communication in one thread.
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  // Run executor in a separate thread to handle ROS 2 callbacks continuously.
  // [&executor] captures the existing executor by reference.
  std::thread spinner([&executor]() { executor.spin(); });

  rclcpp::sleep_for(std::chrono::seconds(2));
  node->run();

  rclcpp::shutdown();
  spinner.join();

  return 0;
}