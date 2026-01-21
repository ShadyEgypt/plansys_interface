#include "navigate_action_node.hpp"

using namespace std::chrono_literals;

class NavigateAction : public plansys2::ActionExecutorClient
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNav = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  NavigateAction()
  : plansys2::ActionExecutorClient("navigate", 250ms),
    goal_sent_(false)
  {}

private:
  rclcpp_action::Client<NavigateToPose>::SharedPtr nav_client_;
  bool goal_sent_;

  geometry_msgs::msg::PoseStamped waypoint_to_pose(const Waypoint & wp)
  {
    geometry_msgs::msg::PoseStamped pose;
    pose.header.frame_id = wp.frame_id;
    pose.header.stamp = now();
    pose.pose.position.x = wp.x;
    pose.pose.position.y = wp.y;
    pose.pose.position.z = wp.z;
    pose.pose.orientation.x = wp.qx;
    pose.pose.orientation.y = wp.qy;
    pose.pose.orientation.z = wp.qz;
    pose.pose.orientation.w = wp.qw;
    return pose;
  }

void do_work() override
{
  if (!nav_client_)
  {
    nav_client_ =
      rclcpp_action::create_client<NavigateToPose>(
        shared_from_this(),
        "navigate_to_pose");
  }

  const auto & args = get_arguments();
  std::string to_wp = args[2];

  if (!nav_client_->wait_for_action_server(1s))
  {
    send_feedback(0.0, "Waiting for Nav2...");
    return;
  }

  if (!goal_sent_)
  {
    // 🔁 LOAD YAML EVERY GOAL
    auto waypoints =
      load_waypoints(std::string(std::getenv("HOME")) + "/ros2_ws/waypoints.yaml");

    NavigateToPose::Goal goal;
    auto gazebo_pose = waypoint_to_pose(waypoints.at(to_wp));
    auto map_pose    = transform_gazebo_to_map(gazebo_pose);
    goal.pose = map_pose;

    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();

    options.feedback_callback =
      [this](GoalHandleNav::SharedPtr,
             const std::shared_ptr<const NavigateToPose::Feedback> fb)
      {
        std::stringstream ss;
        ss << "Distance remaining: "
           << std::fixed << std::setprecision(2)
           << fb->distance_remaining << " m";
        send_feedback(0.0, ss.str());
      };

    options.result_callback =
      [this](const GoalHandleNav::WrappedResult & result)
      {
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED)
          finish(true, 1.0, "Navigation succeeded");
        else
          finish(false, 0.0, "Navigation failed");

        goal_sent_ = false;
      };

    nav_client_->async_send_goal(goal, options);
    goal_sent_ = true;
  }
}

};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<NavigateAction>();

  node->set_parameter(rclcpp::Parameter("action_name", "navigate"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
}
