#include <memory>
#include <algorithm>
#include <map>
#include <vector>
#include <string>
#include <filesystem>
#include <fstream>

#include "plansys2_executor/ActionExecutorClient.hpp"
#include "rclcpp/rclcpp.hpp"
#include "yaml-cpp/yaml.h"

using namespace std::chrono_literals;
namespace fs = std::filesystem;

class ArrangeWaypoints : public plansys2::ActionExecutorClient
{
public:
  ArrangeWaypoints()
  : plansys2::ActionExecutorClient("arrange_waypoints", 1s)
  {}

private:
  void do_work() override
  {
    try {
      arrange();
      finish(true, 1.0, "Waypoints arranged successfully");
    } catch (const std::exception & e) {
      finish(false, 0.0, e.what());
    }
  }

  void arrange()
  {
    /* ------------------------------
     * Paths
     * ------------------------------ */
    const std::string base =
      std::string(std::getenv("HOME")) + "/ros2_ws/";

    const std::string marker_file = base + "marker_waypoint.yaml";
    const std::string waypoint_file = base + "waypoints.yaml";
    const std::string output_file = base + "waypoints.yaml";

    if (!fs::exists(marker_file) || !fs::exists(waypoint_file)) {
      throw std::runtime_error("Required YAML file missing");
    }

    /* ------------------------------
     * Load marker → waypoint map
     * ------------------------------ */
    YAML::Node marker_yaml = YAML::LoadFile(marker_file);

    std::map<std::string, int> marker_map;
    for (const auto & it : marker_yaml) {
      marker_map[it.first.as<std::string>()] =
        it.second.as<int>();
    }

    /* ------------------------------
     * Sort waypoints by marker ID
     * ------------------------------ */
    std::vector<std::string> sorted_by_marker;
    for (const auto & [wp, id] : marker_map) {
      sorted_by_marker.push_back(wp);
    }

    std::sort(
      sorted_by_marker.begin(),
      sorted_by_marker.end(),
      [&](const std::string & a, const std::string & b) {
        return marker_map[a] < marker_map[b];
      });

    /* ------------------------------
     * Canonical names: wp1..wpN
     * ------------------------------ */
    std::map<std::string, std::string> rename_map;
    for (size_t i = 0; i < sorted_by_marker.size(); ++i) {
      rename_map[sorted_by_marker[i]] =
        "wp" + std::to_string(i + 1);
    }

    /* ------------------------------
     * Load waypoints.yaml
     * ------------------------------ */
    YAML::Node wp_yaml = YAML::LoadFile(waypoint_file);
    YAML::Node wp_list = wp_yaml["waypoints"];

    if (!wp_list || !wp_list.IsSequence()) {
      throw std::runtime_error("Invalid waypoints.yaml format");
    }

    /* ------------------------------
     * Rename only the 'name' field
     * ------------------------------ */
    for (auto wp : wp_list) {
      std::string old_name = wp["name"].as<std::string>();

      if (rename_map.count(old_name) == 0) {
        throw std::runtime_error(
          "Waypoint '" + old_name + "' missing in marker map");
      }

      wp["name"] = rename_map[old_name];
    }

    /* ------------------------------
     * Write output file
     * ------------------------------ */
    YAML::Node out;
    out["waypoints"] = wp_list;

    std::ofstream fout(output_file);
    fout << out;
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  auto node = std::make_shared<ArrangeWaypoints>();

  node->set_parameter(
    rclcpp::Parameter("action_name", "arrange_waypoints"));

  node->trigger_transition(
    lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE);

  rclcpp::spin(node->get_node_base_interface());

  rclcpp::shutdown();
  return 0;
}
