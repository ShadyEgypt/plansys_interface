#include <memory>
#include <algorithm>
#include <string>

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "ex_assignment1_interfaces/action/servo_marker.hpp"

using namespace std::chrono_literals;
using ServoMarker = ex_assignment1_interfaces::action::ServoMarker;

class DoServoLast : public plansys2::ActionExecutorClient
{
public:
  DoServoLast()
  : plansys2::ActionExecutorClient("do_servo_last", 1s)
  {
    progress_ = 0.0;

    action_client_ =
      rclcpp_action::create_client<ServoMarker>(this, "servo_marker");
  }

private:
  void do_work() override
  {
    if (!goal_sent_) {
      if (!action_client_->wait_for_action_server(2s)) {
        RCLCPP_ERROR(get_logger(), "servo_marker action server not available");
        finish(false, 0.0, "Action server not available");
        return;
      }

      int marker_id = extract_marker_id();
      if (marker_id < 0) {
        finish(false, 0.0, "Invalid marker id");
        return;
      }

      ServoMarker::Goal goal;
      goal.marker_id = marker_id;

      auto send_goal_options =
        rclcpp_action::Client<ServoMarker>::SendGoalOptions();

      send_goal_options.feedback_callback =
        [this](auto, const auto & feedback) {
          send_feedback(progress_, feedback->feedback);
        };

      send_goal_options.result_callback =
        [this](const auto & result) {
          if (result.result->success) {
            finish(true, 1.0, result.result->message);
          } else {
            finish(false, progress_, result.result->message);
          }
          goal_sent_ = false;
          progress_ = 0.0;
        };

      action_client_->async_send_goal(goal, send_goal_options);
      goal_sent_ = true;
    }

    progress_ = std::min(1.0f, progress_ + 0.05f);
    send_feedback(progress_, "Servoing marker...");
  }

  int extract_marker_id()
  {
    auto args = get_arguments();

    if (args.size() < 3) {
      RCLCPP_ERROR(get_logger(), "Not enough arguments for do_servo action");
      return -1;
    }

    const std::string & marker = args[2];  // ?m

    // Expect format: m1, m2, m3 ...
    if (marker.size() < 2 || marker[0] != 'm') {
      RCLCPP_ERROR(get_logger(), "Invalid marker format: %s", marker.c_str());
      return -1;
    }

    try {
      return std::stoi(marker.substr(1));  // "m2" -> 2
    } catch (...) {
      RCLCPP_ERROR(get_logger(), "Failed to convert marker id: %s", marker.c_str());
      return -1;
    }
  }

  float progress_;
  bool goal_sent_ = false;

  rclcpp_action::Client<ServoMarker>::SharedPtr action_client_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DoServoLast>();

  node->set_parameter(rclcpp::Parameter("action_name", "do_servo_last"));
  node->trigger_transition(lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();

  return 0;
}
