// insert_strategy.hpp
#pragma once

#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/logger.hpp>

/**
 * @brief 插入策略类，提供沿Z轴进行线性插入的功能
 */
class InsertStrategy
{
public:
  /**
   * @brief 执行插入操作
   * @param move_group MoveIt移动组接口
   * @param logger ROS日志记录器
   * @param insert_distance 插入距离（沿Z轴，单位：米）
   * @return true 插入成功，false 插入失败
   */
  static bool execute(moveit::planning_interface::MoveGroupInterface &move_group,
                      rclcpp::Logger logger,
                      double insert_distance);
};
