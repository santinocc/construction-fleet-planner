#pragma once

#include <vector>

#include "cfp/astar.hpp"
#include "cfp/constraints.hpp"
#include "cfp/grid.hpp"

namespace cfp {

// Exact distance from every cell to `goal` on the static grid (BFS from the
// goal), or -1 where the goal can't be reached. Index with grid.index(cell).
// Used as the heuristic for space-time A*: it is the best possible admissible
// heuristic when other robots are ignored, and it is computed once per robot.
std::vector<int> distance_map(const Grid& grid, Cell goal);

struct SpaceTimeOptions {
  // Last time step the search may reach. -1 picks a safe bound automatically:
  // latest constraint time + number of free cells (see docs/03).
  int max_time = -1;
  // Optional precomputed distance_map(grid, goal). CBS reuses one per robot
  // instead of recomputing it for every replan. Must match grid and goal.
  const std::vector<int>* heuristic = nullptr;
};

// A* over (cell, time) for ONE robot that must respect `constraints`.
// Each time step the robot moves to a free 4-neighbour or waits in place;
// every step costs 1, including waits. Path[t] is the robot's cell at time t,
// so a wait shows up as the same cell twice in a row.
//
// The robot has arrived only when it is at the goal and no later vertex
// constraint on the goal would force it to leave again.
//
// Throws std::invalid_argument if start or goal is outside the grid or blocked.
SearchResult space_time_astar(const Grid& grid, Cell start, Cell goal,
                              const ConstraintSet& constraints, SpaceTimeOptions options = {});

}  // namespace cfp
