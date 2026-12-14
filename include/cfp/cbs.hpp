#pragma once

#include <cstddef>
#include <vector>

#include "cfp/astar.hpp"
#include "cfp/grid.hpp"
#include "cfp/site.hpp"

namespace cfp {

struct CbsOptions {
  // Give up after this many constraint-tree nodes have been expanded.
  // CBS can't prove an instance unsolvable on its own, so it needs a budget.
  std::size_t max_expansions = 100000;
  // Give up after this much wall-clock time (seconds). <= 0 means no limit.
  double time_limit_s = 30.0;
};

struct CbsResult {
  bool solved = false;
  bool hit_limit = false;          // stopped by max_expansions or time limit
  std::vector<Path> paths;         // one per robot, same order as the input
  int sum_of_costs = 0;            // total arrival time of all robots
  std::size_t high_level_expanded = 0;  // constraint-tree nodes expanded
  std::size_t high_level_generated = 0; // constraint-tree nodes created
  std::size_t low_level_expanded = 0;   // space-time A* nodes, all calls
  double runtime_s = 0.0;
};

// Conflict-Based Search (Sharon et al., 2015): collision-free paths for all
// robots with the minimum sum of costs. Robots move on a 4-connected grid,
// one cell or a wait per time step, and park on their goal when done.
//
// Throws std::invalid_argument if a start or goal is not a free cell.
CbsResult cbs(const Grid& grid, const std::vector<RobotTask>& robots, CbsOptions options = {});

}  // namespace cfp
