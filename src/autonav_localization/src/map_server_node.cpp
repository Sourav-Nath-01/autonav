// Publishes a static occupancy map on /map, latched, so the localizer and planner can
// subscribe at any time and still receive it.
//
// This replaces nav2_map_server for the parts this project needs: one process instead of a
// lifecycle-managed node, no Nav2 dependency, and the map decode path is our own tested code.

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "autonav_localization/conversions.hpp"
#include "autonav_localization/map_loader.hpp"

namespace autonav_localization
{

class MapServerNode : public rclcpp::Node
{
public:
  MapServerNode()
  : rclcpp::Node("map_server")
  {
    const auto yaml_path = declare_parameter<std::string>("map_yaml", "");
    frame_id_ = declare_parameter<std::string>("frame_id", "map");
    const auto topic = declare_parameter<std::string>("map_topic", "map");

    if (yaml_path.empty()) {
      throw std::runtime_error("The 'map_yaml' parameter is required");
    }

    grid_ = loadMapFromYaml(yaml_path);
    RCLCPP_INFO(
      get_logger(), "Loaded %s: %dx%d cells at %.3f m, origin (%.2f, %.2f)", yaml_path.c_str(),
      grid_.width(), grid_.height(), grid_.resolution(), grid_.originX(), grid_.originY());

    // Transient-local + reliable is the latching QoS: late subscribers get the last map.
    rclcpp::QoS qos(1);
    qos.transient_local().reliable();
    publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(topic, qos);
    publish();
  }

private:
  void publish()
  {
    auto msg = gridToMsg(grid_, frame_id_);
    msg.header.stamp = now();
    msg.info.map_load_time = msg.header.stamp;
    publisher_->publish(std::move(msg));
  }

  std::string frame_id_;
  autonav::OccupancyGrid grid_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr publisher_;
};

}  // namespace autonav_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<autonav_localization::MapServerNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("map_server"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
