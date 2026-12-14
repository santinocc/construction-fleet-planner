// Prioritized planning baseline. Design notes: docs/05-benchmarks.md
#include "cfp/prioritized.hpp"

#include <chrono>
#include <stdexcept>

#include "cfp/conflicts.hpp"
#include "cfp/constraints.hpp"
#include "cfp/space_time_astar.hpp"

namespace cfp {

PrioritizedResult prioritized_planning(const Grid& grid, const std::vector<RobotTask>& robots) {
  for (const auto& r : robots) {
    if (!grid.is_free(r.start) || !grid.is_free(r.goal)) {
      throw std::invalid_argument("prioritized_planning: robot " + r.id + " has a blocked start or goal");
    }
  }
  const auto t0 = std::chrono::steady_clock::now();
  PrioritizedResult result;

  // Constraints shared by every later robot: they grow as each robot is fixed.
  ConstraintSet reserved;
  for (std::size_t i = 0; i < robots.size(); ++i) {
    const SearchResult r = space_time_astar(grid, robots[i].start, robots[i].goal, reserved);
    result.low_level_expanded += r.expanded;
    if (!r.found) {
      result.failed_robot = static_cast<int>(i);
      break;
    }
    const Path& p = r.path;
    for (std::size_t t = 0; t < p.size(); ++t) {
      const int time = static_cast<int>(t);
      reserved.add(VertexConstraint{p[t], time});
      // A later robot may not take this edge the other way in the same step.
      if (t > 0 && p[t] != p[t - 1]) reserved.add(EdgeConstraint{p[t], p[t - 1], time});
    }
    // Parked on its goal from arrival on, for good.
    reserved.add_blocked_from(p.back(), static_cast<int>(p.size()) - 1);
    result.paths.push_back(p);
  }

  result.solved = result.failed_robot < 0;
  if (result.solved) result.sum_of_costs = sum_of_costs(result.paths);
  result.runtime_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  return result;
}

}  // namespace cfp
