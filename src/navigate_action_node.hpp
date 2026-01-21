#ifndef NAVIGATE_ACTION_NODE_HPP_
#define NAVIGATE_ACTION_NODE_HPP_

#include <memory>
#include <map>
#include <string>
#include <yaml-cpp/yaml.h>
#include <sstream>
#include <iomanip>
#include <cstdlib>

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

/// Convenience aliases
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandleNav  = rclcpp_action::ClientGoalHandle<NavigateToPose>;

/// Waypoint description loaded from YAML
struct Waypoint
{
  std::string name;
  std::string frame_id;

  double x;
  double y;
  double z;

  double qx;
  double qy;
  double qz;
  double qw;
};

/// Load waypoints from a YAML file
inline std::map<std::string, Waypoint>
load_waypoints(const std::string & yaml_path)
{
  std::map<std::string, Waypoint> waypoints;

  YAML::Node config = YAML::LoadFile(yaml_path);
  auto wp_list = config["waypoints"];

  for (const auto & wp : wp_list)
  {
    Waypoint w;
    w.name     = wp["name"].as<std::string>();
    w.frame_id = wp["frame_id"].as<std::string>();

    w.x = wp["position"]["x"].as<double>();
    w.y = wp["position"]["y"].as<double>();
    w.z = wp["position"]["z"].as<double>();

    w.qx = wp["orientation"]["x"].as<double>();
    w.qy = wp["orientation"]["y"].as<double>();
    w.qz = wp["orientation"]["z"].as<double>();
    w.qw = wp["orientation"]["w"].as<double>();

    waypoints[w.name] = w;
  }

  return waypoints;
}

/// Convert Waypoint → PoseStamped
inline geometry_msgs::msg::PoseStamped
waypoint_to_pose(
  const Waypoint & wp,
  const rclcpp::Time & stamp)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = wp.frame_id;
  pose.header.stamp    = stamp;

  pose.pose.position.x = wp.x;
  pose.pose.position.y = wp.y;
  pose.pose.position.z = wp.z;

  pose.pose.orientation.x = wp.qx;
  pose.pose.orientation.y = wp.qy;
  pose.pose.orientation.z = wp.qz;
  pose.pose.orientation.w = wp.qw;

  return pose;
}

geometry_msgs::msg::PoseStamped
transform_gazebo_to_map(
  const geometry_msgs::msg::PoseStamped & in)
{
  geometry_msgs::msg::PoseStamped out = in;

  const double x = in.pose.position.x;
  const double y = in.pose.position.y;

  // 90° CCW rotation + translation (1,1)
  out.pose.position.x = -y + 1.0;
  out.pose.position.y =  x - 1.0;

  // Orientation: rotate yaw by +90°
  tf2::Quaternion q_in, q_rot, q_out;
  tf2::fromMsg(in.pose.orientation, q_in);

  q_rot.setRPY(0.0, 0.0, M_PI_2);  // +90°
  q_out = q_rot * q_in;

  out.pose.orientation = tf2::toMsg(q_out);

  // IMPORTANT: Nav2 expects map frame
  out.header.frame_id = "map";

  return out;
}

#endif  // NAVIGATE_ACTION_NODE_HPP_
