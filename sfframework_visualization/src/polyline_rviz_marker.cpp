#include <array>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sfframework/msg/compressed_haptic_map.hpp"
#include "sfframework/msg/stochastic_vertex.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace sfframework_visualization
{

class PolylineRvizMarkerNode : public rclcpp::Node
{
public:
  PolylineRvizMarkerNode()
  : rclcpp::Node("polyline_rviz_marker")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "compressed_haptic_map");
    output_topic_ = declare_parameter<std::string>("output_topic", "compressed_haptic_polylines");
    line_width_ = declare_parameter<double>("line_width", 0.01);
    obstacle_color_ = readColorParam("obstacle_color", {0.05f, 0.8f, 0.2f, 1.0f});
    occluded_color_ = readColorParam("occluded_color", {0.7f, 0.2f, 0.8f, 1.0f});
    free_color_ = readColorParam("free_color", {0.8f, 0.8f, 0.8f, 0.0f});

    marker_publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      output_topic_,
      rclcpp::SystemDefaultsQoS());
    map_subscription_ = create_subscription<sfframework::msg::CompressedHapticMap>(
      input_topic_,
      rclcpp::SystemDefaultsQoS(),
      std::bind(&PolylineRvizMarkerNode::handleMap, this, std::placeholders::_1));

    parameters_callback_handle_ = add_on_set_parameters_callback(
      std::bind(&PolylineRvizMarkerNode::onParameters, this, std::placeholders::_1));
  }

private:
  using Color = std::array<float, 4>;

  static void applyColor(visualization_msgs::msg::Marker &marker, const Color &color)
  {
    marker.color.r = color[0];
    marker.color.g = color[1];
    marker.color.b = color[2];
    marker.color.a = color[3];
  }

  Color readColorParam(const std::string &name, const Color &fallback)
  {
    const auto value = declare_parameter<std::vector<double>>(name, {
      static_cast<double>(fallback[0]),
      static_cast<double>(fallback[1]),
      static_cast<double>(fallback[2]),
      static_cast<double>(fallback[3])});
    if (value.size() != 4) {
      RCLCPP_WARN(get_logger(), "Parameter '%s' must have 4 entries (r,g,b,a).", name.c_str());
      return fallback;
    }

    return {
      static_cast<float>(value[0]),
      static_cast<float>(value[1]),
      static_cast<float>(value[2]),
      static_cast<float>(value[3])};
  }

  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> &params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto &param : params) {
      if (param.get_name() == "line_width") {
        line_width_ = param.as_double();
        continue;
      }

      if (param.get_name() == "obstacle_color") {
        if (!updateColorFromParam(param, obstacle_color_, result)) {
          return result;
        }
      } else if (param.get_name() == "occluded_color") {
        if (!updateColorFromParam(param, occluded_color_, result)) {
          return result;
        }
      } else if (param.get_name() == "free_color") {
        if (!updateColorFromParam(param, free_color_, result)) {
          return result;
        }
      }
    }

    return result;
  }

  bool updateColorFromParam(
    const rclcpp::Parameter &param,
    Color &target,
    rcl_interfaces::msg::SetParametersResult &result)
  {
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
      result.successful = false;
      result.reason = "Color parameters must be double arrays.";
      return false;
    }

    const auto value = param.as_double_array();
    if (value.size() != 4) {
      result.successful = false;
      result.reason = "Color parameters must have 4 entries (r,g,b,a).";
      return false;
    }

    target = {
      static_cast<float>(value[0]),
      static_cast<float>(value[1]),
      static_cast<float>(value[2]),
      static_cast<float>(value[3])};
    return true;
  }

  void handleMap(const sfframework::msg::CompressedHapticMap::SharedPtr msg)
  {
    visualization_msgs::msg::MarkerArray marker_array;

    visualization_msgs::msg::Marker delete_all;
    delete_all.header = msg->header;
    delete_all.ns = "compressed_haptic_polylines";
    delete_all.id = 0;
    delete_all.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.push_back(delete_all);

    const auto &vertices = msg->vertices;
    if (vertices.size() < 2) {
      marker_publisher_->publish(marker_array);
      return;
    }

    int marker_id = 1;
    for (std::size_t i = 0; i < vertices.size(); ++i) {
      const auto &vertex = vertices[i];
      const auto &next_vertex = vertices[(i + 1) % vertices.size()];

      visualization_msgs::msg::Marker marker;
      marker.header = msg->header;
      marker.ns = "compressed_haptic_polylines";
      marker.id = marker_id++;
      marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.orientation.w = 1.0;

      if(vertex.state == sfframework::msg::StochasticVertex::STATE_OBSTACLE){
        marker.scale.x = static_cast<float>(vertex.perpendicular_std*2);
      }
      else{
        marker.scale.x = static_cast<float>(line_width_);
      }

      switch (vertex.state) {
        case sfframework::msg::StochasticVertex::STATE_OBSTACLE:
          applyColor(marker, obstacle_color_);
          break;
        case sfframework::msg::StochasticVertex::STATE_FREE_SPACE:
          applyColor(marker, free_color_);
          break;
        case sfframework::msg::StochasticVertex::STATE_OCCLUDED:
        default:
          applyColor(marker, occluded_color_);
          break;
      }

      geometry_msgs::msg::Point p_start;
      p_start.x = static_cast<double>(vertex.x);
      p_start.y = static_cast<double>(vertex.y);
      p_start.z = 0.0;

      geometry_msgs::msg::Point p_end;
      p_end.x = static_cast<double>(next_vertex.x);
      p_end.y = static_cast<double>(next_vertex.y);
      p_end.z = 0.0;

      marker.points.push_back(p_start);
      marker.points.push_back(p_end);
      marker_array.markers.push_back(marker);
    }

    marker_publisher_->publish(marker_array);
  }

  std::string input_topic_;
  std::string output_topic_;
  double line_width_ = 0.01;
  Color obstacle_color_{};
  Color occluded_color_{};
  Color free_color_{};

  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  rclcpp::Subscription<sfframework::msg::CompressedHapticMap>::SharedPtr map_subscription_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_callback_handle_;
};

}  // namespace sfframework_visualization

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sfframework_visualization::PolylineRvizMarkerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
