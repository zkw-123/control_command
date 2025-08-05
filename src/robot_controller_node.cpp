#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <sstream>
#include <chrono>
#include <moveit/move_group_interface/move_group_interface.h>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit_msgs/msg/robot_trajectory.hpp>
#include "insert_strategy.hpp"

class RobotController : public rclcpp::Node {
public:
  RobotController() : Node("robot_controller", 
                      rclcpp::NodeOptions().use_intra_process_comms(false)
                                           .parameter_overrides({{"use_sim_time", true}})),
                      command_count_(0) {
    
    // 强制设置仿真时间（确保在仿真环境中正常工作）
    RCLCPP_INFO(this->get_logger(), "Using simulation time for Gazebo compatibility");
    
    // Wait for move_group and parameters to be ready
    RCLCPP_INFO(this->get_logger(), "Waiting for move_group to be ready...");
    waitForMoveGroup();
    
    // Initialize move_group after parameters are ready
    RCLCPP_INFO(this->get_logger(), "Initializing MoveGroupInterface...");
    try {
      move_group_ = std::make_shared<moveit::planning_interface::MoveGroupInterface>(
          std::shared_ptr<rclcpp::Node>(this), "arm");
      RCLCPP_INFO(this->get_logger(), "MoveGroupInterface initialized successfully!");
    } catch (const std::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize MoveGroupInterface: %s", e.what());
      throw;
    }
    
    command_sub_ = this->create_subscription<std_msgs::msg::String>(
        "robot_command", 10,
        std::bind(&RobotController::commandCallback, this, std::placeholders::_1));
    
    // Startup information
    RCLCPP_INFO(this->get_logger(), "========================================");
    RCLCPP_INFO(this->get_logger(), "Robot Controller Node Initialized");
    RCLCPP_INFO(this->get_logger(), "Listening on topic: /robot_command");
    RCLCPP_INFO(this->get_logger(), "Planning group: %s", move_group_->getName().c_str());
    RCLCPP_INFO(this->get_logger(), "Ready to receive commands...");
    RCLCPP_INFO(this->get_logger(), "========================================");
    
    printSupportedCommands();
  }

private:
  std::shared_ptr<moveit::planning_interface::MoveGroupInterface> move_group_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr command_sub_;
  uint32_t command_count_;

  void waitForMoveGroup() {
    // Wait for move_group node to be available
    while (rclcpp::ok()) {
      auto node_names = this->get_node_names();
      bool move_group_found = false;
      for (const auto& name : node_names) {
        if (name == "/move_group") {
          move_group_found = true;
          break;
        }
      }
      
      if (move_group_found) {
        RCLCPP_INFO(this->get_logger(), "move_group node found, checking parameters...");
        
        // Check if robot_description_semantic parameter exists
        auto parameters_client = std::make_shared<rclcpp::SyncParametersClient>(this, "/move_group");
        if (parameters_client->wait_for_service(std::chrono::seconds(5))) {
          try {
            auto parameters = parameters_client->get_parameters({"robot_description_semantic"});
            if (!parameters.empty() && !parameters[0].as_string().empty()) {
              RCLCPP_INFO(this->get_logger(), "robot_description_semantic parameter found!");
              
              // Copy parameters to this node
              RCLCPP_INFO(this->get_logger(), "Copying parameters to local node...");
              copyParametersFromMoveGroup();
              
              rclcpp::sleep_for(std::chrono::seconds(2));
              break;
            }
          } catch (const std::exception& e) {
            RCLCPP_WARN(this->get_logger(), "Error checking parameters: %s", e.what());
          }
        }
      }
      
      RCLCPP_INFO(this->get_logger(), "Waiting for move_group and parameters...");
      rclcpp::sleep_for(std::chrono::seconds(2));
    }
  }

  bool detectSimulationEnvironment() {
    // 检测是否有Gazebo节点来判断仿真环境
    auto node_names = this->get_node_names();
    for (const auto& name : node_names) {
      if (name.find("gazebo") != std::string::npos) {
        return true;  // 找到Gazebo节点，使用仿真时间
      }
    }
    return false;  // 没有找到Gazebo，使用真实时间
  }

  void copyParametersFromMoveGroup() {
    auto parameters_client = std::make_shared<rclcpp::SyncParametersClient>(this, "/move_group");
    
    try {
      // Get required parameters from move_group
      auto params = parameters_client->get_parameters({
        "robot_description",
        "robot_description_semantic"
      });
      
      if (params.size() >= 2) {
        // Declare and set parameters on this node
        this->declare_parameter("robot_description", params[0].as_string());
        this->declare_parameter("robot_description_semantic", params[1].as_string());
        
        RCLCPP_INFO(this->get_logger(), "Parameters copied successfully!");
      } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to get all required parameters");
      }
    } catch (const std::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Error copying parameters: %s", e.what());
    }
  }

  void printSupportedCommands() {
    RCLCPP_INFO(this->get_logger(), "Supported Command Formats:");
    RCLCPP_INFO(this->get_logger(), "  pose <x> <y> <z>           - Move to cartesian position");
    RCLCPP_INFO(this->get_logger(), "  joints <j1> <j2> ... <jN>  - Move to joint positions");
    RCLCPP_INFO(this->get_logger(), "  insert <distance>          - Linear insertion along Z-axis");
    RCLCPP_INFO(this->get_logger(), "  current                    - Get current robot status");
    RCLCPP_INFO(this->get_logger(), "========================================");
  }

  void commandCallback(const std_msgs::msg::String::SharedPtr msg) {
    command_count_++;
    std::string command = msg->data;
    
    RCLCPP_INFO(this->get_logger(), "[Command #%d] Input received: '%s'", command_count_, command.c_str());
    
    std::istringstream iss(command);
    std::string type;
    iss >> type;

    if (type.empty()) {
      RCLCPP_WARN(this->get_logger(), "Empty command received");
      return;
    }

    RCLCPP_INFO(this->get_logger(), "Command parsed successfully, type: '%s'", type.c_str());
    RCLCPP_INFO(this->get_logger(), "Starting control execution...");

    auto start_time = this->get_clock()->now();

    if (type == "pose") {
      double x, y, z;
      if (iss >> x >> y >> z) {
        RCLCPP_INFO(this->get_logger(), "Pose command parameters: x=%.3f, y=%.3f, z=%.3f", x, y, z);
        moveToPose(x, y, z);
      } else {
        RCLCPP_ERROR(this->get_logger(), "Invalid pose parameters. Expected: pose <x> <y> <z>");
      }
    } 
    else if (type == "joints") {
      std::vector<double> joints;
      double val;
      while (iss >> val) {
        joints.push_back(val);
      }
      if (!joints.empty()) {
        RCLCPP_INFO(this->get_logger(), "Joint command parameters: [%lu joints]", joints.size());
        for (size_t i = 0; i < joints.size(); ++i) {
          RCLCPP_INFO(this->get_logger(), "  Joint %zu: %.3f rad", i+1, joints[i]);
        }
        moveToJoints(joints);
      } else {
        RCLCPP_ERROR(this->get_logger(), "No joint values provided. Expected: joints <j1> <j2> ... <jN>");
      }
    } 
    else if (type == "insert") {
      double dz;
      if (iss >> dz) {
        RCLCPP_INFO(this->get_logger(), "Insert command parameters: distance=%.4f m", dz);
        executeInsert(dz);
      } else {
        RCLCPP_ERROR(this->get_logger(), "Invalid insert parameter. Expected: insert <distance>");
      }
    } 
    else if (type == "current" || type == "status") {
      getCurrentStatus();
    }
    else {
      RCLCPP_ERROR(this->get_logger(), "Unknown command type: '%s'", type.c_str());
      RCLCPP_INFO(this->get_logger(), "Use one of: pose, joints, insert, current");
    }

    auto end_time = this->get_clock()->now();
    auto duration = end_time - start_time;
    RCLCPP_INFO(this->get_logger(), "Command #%d execution time: %.2f seconds", 
                command_count_, duration.seconds());
    RCLCPP_INFO(this->get_logger(), "========================================");
  }

  void moveToPose(double x, double y, double z) {
    RCLCPP_INFO(this->get_logger(), "Setting target pose...");
    
    geometry_msgs::msg::Pose pose;
    pose.position.x = x;
    pose.position.y = y;
    pose.position.z = z;
    pose.orientation.w = 1.0;

    // Wait for current state to be available
    RCLCPP_INFO(this->get_logger(), "Waiting for current robot state...");
    move_group_->getCurrentState(10.0);  // Wait up to 10 seconds
    
    auto current = move_group_->getCurrentPose().pose;
    double distance = sqrt(pow(x - current.position.x, 2) + 
                          pow(y - current.position.y, 2) + 
                          pow(z - current.position.z, 2));
    
    RCLCPP_INFO(this->get_logger(), "Current position: (%.3f, %.3f, %.3f)", 
                current.position.x, current.position.y, current.position.z);
    RCLCPP_INFO(this->get_logger(), "Target position: (%.3f, %.3f, %.3f)", x, y, z);
    RCLCPP_INFO(this->get_logger(), "Distance to target: %.3f m", distance);
    
    // 检查目标是否在合理范围内
    if (distance > 1.0) {
      RCLCPP_WARN(this->get_logger(), "Target is far from current position (%.3f m). This might be unreachable.", distance);
    }
    
    // Set planning time and attempts
    move_group_->setPlanningTime(10.0);
    move_group_->setNumPlanningAttempts(5);
    
    RCLCPP_INFO(this->get_logger(), "Planning motion...");
    move_group_->setPoseTarget(pose);
    
    RCLCPP_INFO(this->get_logger(), "Executing pose motion...");
    bool success = static_cast<bool>(move_group_->move());

    if (success) {
      RCLCPP_INFO(this->get_logger(), "Pose motion completed successfully!");
      RCLCPP_INFO(this->get_logger(), "Final position: (%.3f, %.3f, %.3f)", x, y, z);
    } else {
      RCLCPP_ERROR(this->get_logger(), "Pose motion failed!");
      RCLCPP_ERROR(this->get_logger(), "Possible causes: unreachable position, collision, joint limits");
    }
  }

  void moveToJoints(const std::vector<double> &joints) {
    RCLCPP_INFO(this->get_logger(), "Setting target joint positions...");
    
    auto current_joints = move_group_->getCurrentJointValues();
    RCLCPP_INFO(this->get_logger(), "Current joint positions:");
    for (size_t i = 0; i < current_joints.size() && i < joints.size(); ++i) {
      double diff = joints[i] - current_joints[i];
      RCLCPP_INFO(this->get_logger(), "  Joint %zu: %.3f -> %.3f (delta %.3f rad)", 
                  i+1, current_joints[i], joints[i], diff);
    }

    RCLCPP_INFO(this->get_logger(), "Planning joint motion...");
    move_group_->setJointValueTarget(joints);
    
    RCLCPP_INFO(this->get_logger(), "Executing joint motion...");
    bool success = static_cast<bool>(move_group_->move());

    if (success) {
      RCLCPP_INFO(this->get_logger(), "Joint motion completed successfully!");
    } else {
      RCLCPP_ERROR(this->get_logger(), "Joint motion failed!");
      RCLCPP_ERROR(this->get_logger(), "Possible causes: invalid joint values, joint limits, collision");
    }
  }

  void executeInsert(double dz) {
    if (std::abs(dz) < 1e-6) {
      RCLCPP_WARN(this->get_logger(), "Insert distance too small (%.6f m), skipping", dz);
      return;
    }

    auto current_pose = move_group_->getCurrentPose().pose;
    RCLCPP_INFO(this->get_logger(), "Current Z position: %.4f m", current_pose.position.z);
    RCLCPP_INFO(this->get_logger(), "Target Z position: %.4f m", current_pose.position.z + dz);
    
    RCLCPP_INFO(this->get_logger(), "Attempting insertion using InsertStrategy...");
    bool strategy_success = InsertStrategy::execute(*move_group_, this->get_logger(), dz);
    
    if (!strategy_success) {
      RCLCPP_WARN(this->get_logger(), "InsertStrategy failed, trying fallback method...");
      insertAlongZ(dz);
    }
  }

  void insertAlongZ(double dz) {
    RCLCPP_INFO(this->get_logger(), "Planning cartesian path for insertion...");
    
    std::vector<geometry_msgs::msg::Pose> waypoints;
    geometry_msgs::msg::Pose current_pose = move_group_->getCurrentPose().pose;

    geometry_msgs::msg::Pose target = current_pose;
    target.position.z += dz;
    waypoints.push_back(target);

    moveit_msgs::msg::RobotTrajectory trajectory;
    const double eef_step = 0.005;
    const double jump_threshold = 0.0;
    
    RCLCPP_INFO(this->get_logger(), "Computing cartesian path (step: %.3f m)...", eef_step);
    double fraction = move_group_->computeCartesianPath(
        waypoints, eef_step, jump_threshold, trajectory);

    RCLCPP_INFO(this->get_logger(), "Path planning result: %.1f%% of path achieved", fraction * 100);

    if (fraction > 0.9) {
      RCLCPP_INFO(this->get_logger(), "Cartesian path planning successful!");
      RCLCPP_INFO(this->get_logger(), "Executing linear insertion...");
      
      moveit::planning_interface::MoveGroupInterface::Plan plan;
      plan.trajectory_ = trajectory;
      move_group_->execute(plan);
      
      RCLCPP_INFO(this->get_logger(), "Linear insertion completed successfully!");
      RCLCPP_INFO(this->get_logger(), "Moved %.4f m along Z-axis", dz);
    } else {
      RCLCPP_ERROR(this->get_logger(), "Cartesian path planning failed!");
      RCLCPP_ERROR(this->get_logger(), "Only %.1f%% of path could be planned", fraction * 100);
      RCLCPP_ERROR(this->get_logger(), "Possible causes: obstacles, workspace limits, IK solver issues");
    }
  }

  void getCurrentStatus() {
    RCLCPP_INFO(this->get_logger(), "=== ROBOT CURRENT STATUS ===");
    
    try {
      // Get current pose
      auto current_pose = move_group_->getCurrentPose().pose;
      RCLCPP_INFO(this->get_logger(), "Current End-Effector Position:");
      RCLCPP_INFO(this->get_logger(), "  X: %.4f m", current_pose.position.x);
      RCLCPP_INFO(this->get_logger(), "  Y: %.4f m", current_pose.position.y);
      RCLCPP_INFO(this->get_logger(), "  Z: %.4f m", current_pose.position.z);
      
      RCLCPP_INFO(this->get_logger(), "Current Orientation (Quaternion):");
      RCLCPP_INFO(this->get_logger(), "  X: %.4f", current_pose.orientation.x);
      RCLCPP_INFO(this->get_logger(), "  Y: %.4f", current_pose.orientation.y);
      RCLCPP_INFO(this->get_logger(), "  Z: %.4f", current_pose.orientation.z);
      RCLCPP_INFO(this->get_logger(), "  W: %.4f", current_pose.orientation.w);
      
      // Get current joint values
      auto current_joints = move_group_->getCurrentJointValues();
      RCLCPP_INFO(this->get_logger(), "Current Joint Positions (rad):");
      for (size_t i = 0; i < current_joints.size(); ++i) {
        RCLCPP_INFO(this->get_logger(), "  Joint %zu: %.4f", i+1, current_joints[i]);
      }
      
      // Suggest nearby target positions
      RCLCPP_INFO(this->get_logger(), "=== SUGGESTED NEARBY TARGETS ===");
      double x = current_pose.position.x;
      double y = current_pose.position.y;
      double z = current_pose.position.z;
      
      RCLCPP_INFO(this->get_logger(), "Try these nearby positions:");
      RCLCPP_INFO(this->get_logger(), "  pose %.3f %.3f %.3f  (move +5cm in X)", x+0.05, y, z);
      RCLCPP_INFO(this->get_logger(), "  pose %.3f %.3f %.3f  (move -5cm in X)", x-0.05, y, z);
      RCLCPP_INFO(this->get_logger(), "  pose %.3f %.3f %.3f  (move +5cm in Y)", x, y+0.05, z);
      RCLCPP_INFO(this->get_logger(), "  pose %.3f %.3f %.3f  (move -5cm in Y)", x, y-0.05, z);
      RCLCPP_INFO(this->get_logger(), "  pose %.3f %.3f %.3f  (move +5cm in Z)", x, y, z+0.05);
      RCLCPP_INFO(this->get_logger(), "  pose %.3f %.3f %.3f  (move -5cm in Z)", x, y, z-0.05);
      
      RCLCPP_INFO(this->get_logger(), "Or try insertion commands:");
      RCLCPP_INFO(this->get_logger(), "  insert 0.02   (move 2cm down)");
      RCLCPP_INFO(this->get_logger(), "  insert -0.02  (move 2cm up)");
      
    } catch (const std::exception& e) {
      RCLCPP_ERROR(this->get_logger(), "Failed to get current status: %s", e.what());
    }
    
    RCLCPP_INFO(this->get_logger(), "========================");
  }
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  
  RCLCPP_INFO(rclcpp::get_logger("main"), "Starting Robot Controller Node...");
  
  try {
    auto node = std::make_shared<RobotController>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("main"), "Fatal error: %s", e.what());
    return 1;
  }
  
  RCLCPP_INFO(rclcpp::get_logger("main"), "Robot Controller Node shutting down...");
  rclcpp::shutdown();
  return 0;
}
