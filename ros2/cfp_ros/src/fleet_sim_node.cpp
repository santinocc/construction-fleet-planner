// fleet_sim_node: plays a FleetPlan back in time, as a stand-in for real
// robots following the plan. It subscribes to /fleet_plan and publishes
//   /fleet_markers  visualization_msgs/MarkerArray  robots, labels, goals, paths
//   TF map -> robot_<id>                            each robot's pose
// Positions are interpolated between cells, so motion looks smooth in RViz.
//
// Parameters: step_period_s (seconds per plan time step), rate_hz (update
//             rate), loop (start over after a pause at the end).
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <tuple>

#include "cfp_interfaces/msg/fleet_plan.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "visualization_msgs/msg/marker_array.hpp"

using cfp_interfaces::msg::FleetPlan;
using visualization_msgs::msg::Marker;
using visualization_msgs::msg::MarkerArray;

namespace {

// Same fixed colour order as the animation (tools/animate.py).
constexpr std::array<std::array<float, 3>, 8> kColours{{{0.145f, 0.490f, 0.878f},
                                                        {0.957f, 0.447f, 0.188f},
                                                        {0.000f, 0.722f, 0.580f},
                                                        {0.949f, 0.651f, 0.000f},
                                                        {0.933f, 0.498f, 0.675f},
                                                        {0.000f, 0.541f, 0.090f},
                                                        {0.416f, 0.298f, 0.886f},
                                                        {0.925f, 0.275f, 0.278f}}};

constexpr double kPauseAtEndSteps = 4.0;  // hold the final state before looping

}  // namespace

class FleetSimNode : public rclcpp::Node {
 public:
  FleetSimNode() : Node("fleet_sim") {
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    step_period_ = declare_parameter<double>("step_period_s", 0.5);
    loop_ = declare_parameter<bool>("loop", true);
    const double rate_hz = declare_parameter<double>("rate_hz", 20.0);

    markers_pub_ = create_publisher<MarkerArray>("fleet_markers", 10);
    // Must match the planner's transient-local QoS to receive a plan that
    // was published before this node started.
    plan_sub_ = create_subscription<FleetPlan>(
        "fleet_plan", rclcpp::QoS(1).reliable().transient_local(), [this](FleetPlan::SharedPtr msg) {
          plan_ = msg;
          sim_steps_ = 0.0;
          horizon_ = 0;
          for (const auto& r : plan_->robots) horizon_ = std::max(horizon_, static_cast<int>(r.xs.size()) - 1);
          clear_markers();
          RCLCPP_INFO(get_logger(), "new %s plan for %zu robots, %d time steps", plan_->algorithm.c_str(),
                      plan_->robots.size(), horizon_);
        });
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate_hz), [this, rate_hz] { tick(1.0 / rate_hz); });
  }

 private:
  // Centre of cell (x, y) in the map frame. Site rows run top to bottom,
  // the map's y axis runs bottom to top (see planner_node.cpp).
  std::pair<double, double> to_world(double x, double y) const {
    const double res = plan_->resolution;
    return {(x + 0.5) * res, (static_cast<double>(plan_->height) - 1.0 - y + 0.5) * res};
  }

  Marker base_marker(const std::string& ns, int id, int type) const {
    Marker m;
    m.header.frame_id = "map";
    m.header.stamp = now();
    m.ns = ns;
    m.id = id;
    m.type = type;
    m.action = Marker::ADD;
    m.pose.orientation.w = 1.0;
    return m;
  }

  void clear_markers() {
    MarkerArray arr;
    Marker m;
    m.action = Marker::DELETEALL;
    arr.markers.push_back(m);
    markers_pub_->publish(arr);
  }

  void tick(double dt) {
    if (!plan_) return;
    sim_steps_ += dt / step_period_;
    if (sim_steps_ > horizon_ + kPauseAtEndSteps) sim_steps_ = loop_ ? 0.0 : horizon_ + kPauseAtEndSteps;
    const double t = std::min(sim_steps_, static_cast<double>(horizon_));
    const int t0 = static_cast<int>(std::floor(t));
    const double frac = t - t0;
    const double res = plan_->resolution;

    MarkerArray arr;
    for (std::size_t i = 0; i < plan_->robots.size(); ++i) {
      const auto& r = plan_->robots[i];
      const int last = static_cast<int>(r.xs.size()) - 1;
      const int a = std::min(t0, last), b = std::min(t0 + 1, last);  // parked robots stay on their goal
      const double cx = r.xs[a] + (r.xs[b] - r.xs[a]) * frac;
      const double cy = r.ys[a] + (r.ys[b] - r.ys[a]) * frac;
      const auto [wx, wy] = to_world(cx, cy);
      const auto& c = kColours[i % kColours.size()];
      const int id = static_cast<int>(i);

      Marker body = base_marker("robots", id, Marker::CYLINDER);
      body.pose.position.x = wx;
      body.pose.position.y = wy;
      body.pose.position.z = 0.25 * res;
      body.scale.x = body.scale.y = 0.75 * res;
      body.scale.z = 0.5 * res;
      body.color.r = c[0], body.color.g = c[1], body.color.b = c[2], body.color.a = 1.0f;
      arr.markers.push_back(body);

      Marker label = base_marker("labels", id, Marker::TEXT_VIEW_FACING);
      label.pose.position.x = wx;
      label.pose.position.y = wy;
      label.pose.position.z = 0.8 * res;
      label.scale.z = 0.5 * res;
      label.color.r = label.color.g = label.color.b = label.color.a = 1.0f;
      label.text = r.id;
      arr.markers.push_back(label);

      const auto [gx, gy] = to_world(r.xs[last], r.ys[last]);
      Marker goal = base_marker("goals", id, Marker::CUBE);
      goal.pose.position.x = gx;
      goal.pose.position.y = gy;
      goal.scale.x = goal.scale.y = 0.8 * res;
      goal.scale.z = 0.02 * res;
      goal.color.r = c[0], goal.color.g = c[1], goal.color.b = c[2], goal.color.a = 0.35f;
      arr.markers.push_back(goal);

      Marker path = base_marker("paths", id, Marker::LINE_STRIP);
      path.scale.x = 0.08 * res;  // line width
      path.color.r = c[0], path.color.g = c[1], path.color.b = c[2], path.color.a = 0.5f;
      for (int k = 0; k <= last; ++k) {
        geometry_msgs::msg::Point p;
        std::tie(p.x, p.y) = to_world(r.xs[k], r.ys[k]);
        p.z = 0.01;
        path.points.push_back(p);
      }
      arr.markers.push_back(path);

      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = now();
      tf.header.frame_id = "map";
      tf.child_frame_id = "robot_" + r.id;
      tf.transform.translation.x = wx;
      tf.transform.translation.y = wy;
      tf.transform.rotation.w = 1.0;
      tf_->sendTransform(tf);
    }

    Marker clock = base_marker("clock", 0, Marker::TEXT_VIEW_FACING);
    std::tie(clock.pose.position.x, clock.pose.position.y) = to_world(0.0, -1.2);
    clock.pose.position.x += 2.0 * res;
    clock.scale.z = 0.7 * res;
    clock.color.r = clock.color.g = clock.color.b = clock.color.a = 1.0f;
    clock.text = plan_->algorithm + "  t = " + std::to_string(static_cast<int>(std::lround(t))) + " / " +
                 std::to_string(horizon_) + "  total " + std::to_string(plan_->sum_of_costs) + " steps";
    arr.markers.push_back(clock);
    markers_pub_->publish(arr);
  }

  double step_period_ = 0.5;
  bool loop_ = true;
  double sim_steps_ = 0.0;
  int horizon_ = 0;
  FleetPlan::SharedPtr plan_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Publisher<MarkerArray>::SharedPtr markers_pub_;
  rclcpp::Subscription<FleetPlan>::SharedPtr plan_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FleetSimNode>());
  rclcpp::shutdown();
  return 0;
}
