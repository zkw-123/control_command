// insert_strategy.cpp
#include "insert_strategy.hpp"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit_msgs/msg/robot_trajectory.hpp>  // 添加必要的头文件
#include <rclcpp/rclcpp.hpp>

bool InsertStrategy::execute(moveit::planning_interface::MoveGroupInterface &move_group,
                             rclcpp::Logger logger,
                             double insert_distance)
{
  RCLCPP_INFO(logger, "[InsertStrategy] Starting insertion strategy execution...");
  
  geometry_msgs::msg::PoseStamped current_pose = move_group.getCurrentPose();
  geometry_msgs::msg::Pose target_pose = current_pose.pose;

  RCLCPP_INFO(logger, "[InsertStrategy] Current Z: %.4f m", current_pose.pose.position.z);
  
  // move along local Z axis (assuming z+ is the insertion direction)
  target_pose.position.z += insert_distance;
  
  RCLCPP_INFO(logger, "[InsertStrategy] Target Z: %.4f m (delta %.4f m)", 
              target_pose.position.z, insert_distance);

  std::vector<geometry_msgs::msg::Pose> waypoints;
  waypoints.push_back(target_pose);

  RCLCPP_INFO(logger, "[InsertStrategy] Computing optimized cartesian path...");
  
  moveit_msgs::msg::RobotTrajectory trajectory;
  double fraction = move_group.computeCartesianPath(waypoints, 0.01, 0.0, trajectory);

  RCLCPP_INFO(logger, "[InsertStrategy] Path computation result: %.1f%%", fraction * 100);

  if (fraction > 0.9)
  {
    RCLCPP_INFO(logger, "[InsertStrategy] Path planning successful, executing motion...");
    
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    plan.trajectory_ = trajectory;
    
    move_group.execute(plan);
    
    RCLCPP_INFO(logger, "[InsertStrategy] Insertion executed successfully!");
    RCLCPP_INFO(logger, "[InsertStrategy] Final stats: %.1f%% path, %.4f m distance", 
                fraction * 100, insert_distance);
    return true;
  }
  else
  {
    RCLCPP_WARN(logger, "[InsertStrategy] Insufficient path planning quality");
    RCLCPP_WARN(logger, "[InsertStrategy] Only %.1f%% of path could be planned (min: 90%%)", 
                fraction * 100);
    RCLCPP_WARN(logger, "[InsertStrategy] Strategy failed, returning control to main node");
    return false;
  }
}
