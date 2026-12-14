#pragma once

#include <cstddef>
#include <vector>

#include "cfp/astar.hpp"
#include "cfp/grid.hpp"
#include "cfp/site.hpp"

namespace cfp {

struct PrioritizedResult {
  bool solved = false;
  std::vector<Path> paths;        // one per robot planned so far, input order
  int sum_of_costs = 0;           // only meaningful when solved
  int failed_robot = -1;          // index of the first robot with no path
  std::size_t low_level_expanded = 0;
  double runtime_s = 0.0;
};

// Prioritized planning: the fast, simple baseline CBS is compared against.
// Robots are planned one at a time in input order. Each one runs space-time
// A* and treats the robots before it as moving obstacles: it may not share a
// cell or swap with them at any time, and may not enter their goal once they
// have parked there.
//
// Cheap (one search per robot, never backtracks), but neither optimal nor
// complete: an early robot can park on the only way through for a later one,
// and the method never revisits an earlier choice.
//
// Throws std::invalid_argument if a start or goal is not a free cell.
PrioritizedResult prioritized_planning(const Grid& grid, const std::vector<RobotTask>& robots);

}  // namespace cfp
