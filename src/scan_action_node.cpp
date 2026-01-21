#include <memory>
#include <algorithm>
#include <map>
#include <vector>
#include <string>
#include <filesystem>
#include <fstream>
#include "yaml-cpp/yaml.h"

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"

#include "ex_assignment1_interfaces/srv/scan_waypoint.hpp"


using namespace std::chrono_literals;

class ScanAction : public plansys2::ActionExecutorClient
{
public:
  ScanAction()
  : plansys2::ActionExecutorClient("scan_waypoint", 250ms)
  {
    progress_ = 0.0;

    client_ = this->create_client<
      ex_assignment1_interfaces::srv::ScanWaypoint
    >("scan_waypoint");
  }

private:
  void do_work() override
  {
    /* -------------------------------
     * 1️⃣ Get waypoint argument
     * ------------------------------- */
    auto args = get_arguments();

    if (args.size() < 2) {
      finish(false, 0.0, "Waypoint argument missing");
      return;
    }

    std::string waypoint = args[1];  // ?w

    /* -------------------------------
     * 2️⃣ Wait for scanner service
     * ------------------------------- */
    if (!client_->wait_for_service(1s)) {
      send_feedback(progress_, "Waiting for scanner_server...");
      return;
    }

    /* -------------------------------
     * 3️⃣ Call scanner_server ONCE
     * ------------------------------- */
    if (!request_sent_) {
      auto request =
        std::make_shared<ex_assignment1_interfaces::srv::ScanWaypoint::Request>();

      request->waypoint = waypoint;

      future_ = client_->async_send_request(request);
      request_sent_ = true;

      send_feedback(0.2, "Scanning waypoint " + waypoint);
      return;
    }

    /* -------------------------------
     * 4️⃣ Check response
     * ------------------------------- */
    if (future_.valid() &&
        future_.wait_for(0s) == std::future_status::ready)
    {
      auto response = future_.get();

      if (response->success) {
        finish(true, 1.0,
          "Waypoint " + waypoint +
          " mapped to marker " +
          std::to_string(response->marker_id));
      } else {
        finish(false, 0.0, response->message);
      }

      // Reset for next execution
      request_sent_ = false;
      progress_ = 0.0;
    }
  }

  /* -------------------------------
   * Members
   * ------------------------------- */
  float progress_;
  bool request_sent_ {false};

  rclcpp::Client<
    ex_assignment1_interfaces::srv::ScanWaypoint
  >::SharedPtr client_;

  rclcpp::Client<
    ex_assignment1_interfaces::srv::ScanWaypoint
  >::SharedFuture future_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ScanAction>();

  node->set_parameter(
    rclcpp::Parameter("action_name", "scan_waypoint")
  );

  node->trigger_transition(
    lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE
  );

  rclcpp::spin(node->get_node_base_interface());
  rclcpp::shutdown();
  return 0;
}
