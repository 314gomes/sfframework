#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sfframework/msg/compressed_haptic_map.hpp"
#include "sfframework/msg/stochastic_vertex.hpp"

namespace sfframework_visualization
{

class OccupancyGridPublisherNode : public rclcpp::Node
{
public:
  OccupancyGridPublisherNode()
  : rclcpp::Node("occupancy_grid_publisher")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "compressed_haptic_map");
    output_topic_ = declare_parameter<std::string>("output_topic", "compressed_haptic_occupancy_grid");
    map_size_x_ = declare_parameter<double>("map_size_x", 5.0);
    map_size_y_ = declare_parameter<double>("map_size_y", 5.0);
    resolution_ = declare_parameter<double>("resolution", 0.1);

    grid_publisher_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
      output_topic_,
      rclcpp::SystemDefaultsQoS());
    map_subscription_ = create_subscription<sfframework::msg::CompressedHapticMap>(
      input_topic_,
      rclcpp::SystemDefaultsQoS(),
      std::bind(&OccupancyGridPublisherNode::handleMap, this, std::placeholders::_1));

    parameters_callback_handle_ = add_on_set_parameters_callback(
      std::bind(&OccupancyGridPublisherNode::onParameters, this, std::placeholders::_1));
  }

private:
  static constexpr int8_t kUnknownValue = -1;
  static constexpr int8_t kFreeValue = 0;
  static constexpr int8_t kOccupiedValue = 100;

  rcl_interfaces::msg::SetParametersResult onParameters(
    const std::vector<rclcpp::Parameter> &params)
  {
    rcl_interfaces::msg::SetParametersResult result;
    result.successful = true;

    for (const auto &param : params) {
      if (param.get_name() == "map_size_x") {
        if (!updatePositiveDouble(param, map_size_x_, result, "map_size_x")) {
          return result;
        }
      } else if (param.get_name() == "map_size_y") {
        if (!updatePositiveDouble(param, map_size_y_, result, "map_size_y")) {
          return result;
        }
      } else if (param.get_name() == "resolution") {
        if (!updatePositiveDouble(param, resolution_, result, "resolution")) {
          return result;
        }
      }
    }

    return result;
  }

  bool updatePositiveDouble(
    const rclcpp::Parameter &param,
    double &target,
    rcl_interfaces::msg::SetParametersResult &result,
    const std::string &label)
  {
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE) {
      result.successful = false;
      result.reason = label + " must be a double.";
      return false;
    }

    const double value = param.as_double();
    if (value <= 0.0) {
      result.successful = false;
      result.reason = label + " must be positive.";
      return false;
    }

    target = value;
    return true;
  }

  static int precedence(int8_t value)
  {
    if (value == kOccupiedValue) {
      return 2;
    }
    if (value == kFreeValue) {
      return 1;
    }
    return 0;
  }

  static void setCellValue(int8_t &cell, int8_t value)
  {
    if (precedence(value) > precedence(cell)) {
      cell = value;
    }
  }

  static bool inBounds(int x, int y, uint32_t width, uint32_t height)
  {
    return x >= 0 && y >= 0 && x < static_cast<int>(width) && y < static_cast<int>(height);
  }

  static std::size_t cellIndex(int x, int y, uint32_t width)
  {
    return static_cast<std::size_t>(y) * width + static_cast<std::size_t>(x);
  }

  static int toCell(double coordinate, double origin, double resolution)
  {
    return static_cast<int>(std::floor((coordinate - origin) / resolution));
  }

  template <typename Fn>
  static void rasterLine(int x0, int y0, int x1, int y1, Fn &&visit)
  {
    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;

    int x = x0;
    int y = y0;
    while (true) {
      if (!visit(x, y)) {
        break;
      }

      if (x == x1 && y == y1) {
        break;
      }

      const int e2 = 2 * err;
      if (e2 > -dy) {
        err -= dy;
        x += sx;
      }
      if (e2 < dx) {
        err += dx;
        y += sy;
      }
    }
  }

  int8_t valueFromState(uint8_t state) const
  {
    switch (state) {
      case sfframework::msg::StochasticVertex::STATE_OBSTACLE:
        return kOccupiedValue;
      case sfframework::msg::StochasticVertex::STATE_FREE_SPACE:
        return kFreeValue;
      case sfframework::msg::StochasticVertex::STATE_OCCLUDED:
      default:
        return kUnknownValue;
    }
  }

  void handleMap(const sfframework::msg::CompressedHapticMap::SharedPtr msg)
  {
    if (resolution_ <= 0.0 || map_size_x_ <= 0.0 || map_size_y_ <= 0.0) {
      RCLCPP_WARN(get_logger(), "Map size and resolution must be positive.");
      return;
    }

    nav_msgs::msg::OccupancyGrid grid;
    grid.header = msg->header;
    grid.info.resolution = static_cast<float>(resolution_);
    grid.info.width = static_cast<uint32_t>(std::ceil(map_size_x_ / resolution_));
    grid.info.height = static_cast<uint32_t>(std::ceil(map_size_y_ / resolution_));

    const double origin_x = -map_size_x_ / 2.0;
    const double origin_y = -map_size_y_ / 2.0;
    grid.info.origin.position.x = origin_x;
    grid.info.origin.position.y = origin_y;
    grid.info.origin.position.z = 0.0;
    grid.info.origin.orientation.w = 1.0;

    if (grid.info.width == 0 || grid.info.height == 0) {
      RCLCPP_WARN(get_logger(), "OccupancyGrid size is invalid after rounding.");
      return;
    }

    grid.data.assign(
      static_cast<std::size_t>(grid.info.width) * static_cast<std::size_t>(grid.info.height),
      kUnknownValue);

    const std::size_t cell_count = grid.data.size();
    std::vector<uint8_t> edge_mask(cell_count, 0);
    std::vector<std::pair<int, int>> edge_cells;

    const auto &vertices = msg->vertices;
    if (vertices.size() >= 2) {
      for (std::size_t i = 0; i < vertices.size(); ++i) {
        const auto &vertex = vertices[i];
        if (vertex.state != sfframework::msg::StochasticVertex::STATE_OBSTACLE) {
          continue;
        }
        const auto &next_vertex = vertices[(i + 1) % vertices.size()];
        const int x0 = toCell(static_cast<double>(vertex.x), origin_x, resolution_);
        const int y0 = toCell(static_cast<double>(vertex.y), origin_y, resolution_);
        const int x1 = toCell(static_cast<double>(next_vertex.x), origin_x, resolution_);
        const int y1 = toCell(static_cast<double>(next_vertex.y), origin_y, resolution_);

        rasterLine(x0, y0, x1, y1, [&](int x, int y) {
          if (!inBounds(x, y, grid.info.width, grid.info.height)) {
            return true;
          }

          const auto index = cellIndex(x, y, grid.info.width);
          if (!edge_mask[index]) {
            edge_mask[index] = 1;
            edge_cells.emplace_back(x, y);
          }
          return true;
        });
      }
    }

    const int center_x = static_cast<int>(grid.info.width) / 2;
    const int center_y = static_cast<int>(grid.info.height) / 2;
    if (inBounds(center_x, center_y, grid.info.width, grid.info.height) && !edge_cells.empty()) {
      for (const auto &edge_cell : edge_cells) {
        const int target_x = edge_cell.first;
        const int target_y = edge_cell.second;
        rasterLine(center_x, center_y, target_x, target_y, [&](int x, int y) {
          if (!inBounds(x, y, grid.info.width, grid.info.height)) {
            return true;
          }

          auto &cell = grid.data[cellIndex(x, y, grid.info.width)];
          setCellValue(cell, kFreeValue);
          return true;
        });
      }
    }

    for (const auto &edge_cell : edge_cells) {
      auto &cell = grid.data[cellIndex(edge_cell.first, edge_cell.second, grid.info.width)];
      setCellValue(cell, kOccupiedValue);
    }

    grid_publisher_->publish(grid);
  }

  std::string input_topic_;
  std::string output_topic_;
  double map_size_x_ = 5.0;
  double map_size_y_ = 5.0;
  double resolution_ = 0.01;

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_publisher_;
  rclcpp::Subscription<sfframework::msg::CompressedHapticMap>::SharedPtr map_subscription_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_callback_handle_;
};

}  // namespace sfframework_visualization

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sfframework_visualization::OccupancyGridPublisherNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
