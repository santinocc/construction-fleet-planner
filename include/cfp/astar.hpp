#pragma once

#include <cstddef>
#include <vector>

#include "cfp/grid.hpp"

namespace cfp {

// A path is the list of cells a robot visits, start and goal included.
using Path = std::vector<Cell>;

struct SearchResult {
  bool found = false;        // false if the goal can't be reached
  Path path;                 // start..goal inclusive; empty when !found
  std::size_t expanded = 0;  // nodes taken off the open list and expanded
};

// Manhattan distance |dx| + |dy|. On a 4-connected grid with unit step
// cost it never overestimates the true distance (admissible) and obeys
// the triangle inequality (consistent), so A* using it is optimal.
int manhattan(Cell a, Cell b);

// Shortest path for ONE robot on a static grid (other robots ignored).
// 4-connected moves, each move costs 1.
//
// Preconditions: start and goal are free cells.
// Throws std::invalid_argument if start or goal is outside the grid or blocked.
// Returns found == false (not an exception) when the goal is unreachable:
// that is a normal outcome on a site, not a programming error.
SearchResult astar(const Grid& grid, Cell start, Cell goal);

}  // namespace cfp
