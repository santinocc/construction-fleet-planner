// planner_node: loads a site file, plans the whole fleet with CBS (or the
// prioritized-planning baseline) and publishes:
//   /site_map    nav_msgs/OccupancyGrid     the site, for RViz's Map display
//   /fleet_plan  cfp_interfaces/FleetPlan   every robot's cell per time step
// Both use "transient local" QoS: a node that subscribes later (RViz, the
// simulator) still gets the last message, like a latched topic in ROS 1.
//
// Parameters: site_file (required), algorithm ("cbs" | "prioritized"),
//             resolution (metres per cell), time_limit_s (CBS budget).
// Service:    ~/replan (std_srvs/Trigger) plans again with the current
//             parameters, e.g. after `ros2 param set /planner algorithm prioritized`.
// A bad value (unknown algorithm, resolution or time limit <= 0) is rejected
// the moment it is set, so the node never holds a setting it can't plan with.
#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "cfp/cbs.hpp"
#include "cfp/prioritized.hpp"
#include "cfp/site.hpp"
#include "cfp_interfaces/msg/fleet_plan.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_srvs/srv/trigger.hpp"

using cfp_interfaces::msg::FleetPlan;
using cfp_interfaces::msg::RobotPlan;

class PlannerNode : public rclcpp::Node {
 public:
  PlannerNode() : Node("planner") {
    declare_parameter<std::string>("site_file", "");
    declare_parameter<std::string>("algorithm", "cbs");
    declare_parameter<double>("resolution", 1.0);
    declare_parameter<double>("time_limit_s", 5.0);
    param_check_ = add_on_set_parameters_callback(
        [](const std::vector<rclcpp::Parameter>& params) {
          rcl_interfaces::msg::SetParametersResult result;
          result.successful = true;
          for (const auto& p : params) {
            if (p.get_name() == "algorithm" &&
                p.get_type() == rclcpp::ParameterType::PARAMETER_STRING &&
                p.as_string() != "cbs" &&
                p.as_string() != "prioritized") {
              result.successful = false;
              result.reason = "algorithm must be 'cbs' or 'prioritized'";
            } else if ((p.get_name() == "resolution" || p.get_name() == "time_limit_s") &&
                       p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE &&
                       p.as_double() <= 0.0) {
              result.successful = false;
              result.reason = p.get_name() + " must be greater than 0";
            }
          }
          return result;
        });

    const auto latched = rclcpp::QoS(1).reliable().transient_local();
    map_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("site_map", latched);
    plan_pub_ = create_publisher<FleetPlan>("fleet_plan", latched);
    replan_srv_ = create_service<std_srvs::srv::Trigger>(
        "~/replan", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                           std::shared_ptr<std_srvs::srv::Trigger::Response> res) {
          res->success = plan(res->message);
        });

    std::string message;
    plan(message);
  }

 private:
  // Load the site, run the chosen planner, publish map and plan.
  // Returns false (with a reason) if the site can't be loaded or no plan is found.
  bool plan(std::string& message) {
    const std::string file = get_parameter("site_file").as_string();
    const std::string algorithm = get_parameter("algorithm").as_string();
    const double resolution = get_parameter("resolution").as_double();
    if (algorithm != "cbs" && algorithm != "prioritized") {
      message = "algorithm must be 'cbs' or 'prioritized', got '" + algorithm + "'";
      RCLCPP_ERROR(get_logger(), "%s", message.c_str());
      return false;
    }

    std::optional<cfp::Site> loaded;  // Grid has no default constructor
    try {
      loaded.emplace(cfp::load_site_file(file));
    } catch (const std::exception& e) {
      message = std::string("can't load site: ") + e.what();
      RCLCPP_ERROR(get_logger(), "%s", message.c_str());
      return false;
    }
    const cfp::Site& site = *loaded;
    publish_map(site, resolution);

    FleetPlan plan;
    plan.header.stamp = now();
    plan.header.frame_id = "map";
    plan.site_name = site.name;
    plan.algorithm = algorithm;
    plan.width = static_cast<uint32_t>(site.grid.width());
    plan.height = static_cast<uint32_t>(site.grid.height());
    plan.resolution = resolution;

    std::vector<cfp::Path> paths;
    if (algorithm == "cbs") {
      cfp::CbsOptions options;
      options.time_limit_s = get_parameter("time_limit_s").as_double();
      const auto r = cfp::cbs(site.grid, site.robots, options);
      plan.solved = r.solved;
      plan.sum_of_costs = r.sum_of_costs;
      plan.planning_time_ms = r.runtime_s * 1000.0;
      paths = r.paths;
    } else {
      const auto r = cfp::prioritized_planning(site.grid, site.robots);
      plan.solved = r.solved;
      plan.sum_of_costs = r.sum_of_costs;
      plan.planning_time_ms = r.runtime_s * 1000.0;
      paths = r.paths;
    }

    if (!plan.solved) {
      message = algorithm + " found no plan for " + site.name;
      RCLCPP_WARN(get_logger(), "%s", message.c_str());
      return false;
    }
    for (std::size_t i = 0; i < paths.size(); ++i) {
      RobotPlan rp;
      rp.id = site.robots[i].id;
      for (const cfp::Cell c : paths[i]) {
        rp.xs.push_back(c.x);
        rp.ys.push_back(c.y);
      }
      plan.robots.push_back(rp);
    }
    plan_pub_->publish(plan);

    message = algorithm + " planned " + std::to_string(paths.size()) + " robots on " + site.name + ": " +
              std::to_string(plan.sum_of_costs) + " steps in total, " +
              std::to_string(plan.planning_time_ms) + " ms";
    RCLCPP_INFO(get_logger(), "%s", message.c_str());
    return true;
  }

  // Site grid rows run top to bottom; ROS maps run bottom to top (y up), so
  // row y of the site becomes row (height - 1 - y) of the OccupancyGrid.
  void publish_map(const cfp::Site& site, double resolution) {
    nav_msgs::msg::OccupancyGrid map;
    map.header.stamp = now();
    map.header.frame_id = "map";
    map.info.resolution = static_cast<float>(resolution);
    map.info.width = static_cast<uint32_t>(site.grid.width());
    map.info.height = static_cast<uint32_t>(site.grid.height());
    map.info.origin.orientation.w = 1.0;
    map.data.assign(static_cast<std::size_t>(site.grid.width() * site.grid.height()), 0);
    for (int y = 0; y < site.grid.height(); ++y) {
      for (int x = 0; x < site.grid.width(); ++x) {
        const int row = site.grid.height() - 1 - y;
        map.data[static_cast<std::size_t>(row * site.grid.width() + x)] = site.grid.is_free({x, y}) ? 0 : 100;
      }
    }
    map_pub_->publish(map);
  }

  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr map_pub_;
  rclcpp::Publisher<FleetPlan>::SharedPtr plan_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr replan_srv_;
  OnSetParametersCallbackHandle::SharedPtr param_check_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PlannerNode>());
  rclcpp::shutdown();
  return 0;
}
