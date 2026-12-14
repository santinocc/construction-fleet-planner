#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include "cfp/astar.hpp"
#include "cfp/grid.hpp"

namespace cfp {

// Where a robot is at time t. After its path ends it stays parked on its
// last cell (its goal) forever, so it still blocks that cell for others.
Cell position_at(const Path& path, int t);

// A collision between robots a and b.
//  - Vertex: both at `cell` at time `time`.
//  - Edge: during the step from time-1 to time, a moves cell -> other_cell
//    while b moves other_cell -> cell (they swap, passing through each other).
struct Conflict {
  enum class Type { Vertex, Edge };
  Type type = Type::Vertex;
  std::size_t a = 0;
  std::size_t b = 0;
  Cell cell;
  Cell other_cell;  // only used for edge conflicts
  int time = 0;
};

// The earliest conflict in a set of paths (one per robot), or none.
std::optional<Conflict> find_first_conflict(const std::vector<Path>& paths);

// Number of conflicting (pair, time) events. CBS uses it to break ties
// between plans of equal cost: fewer conflicts usually means fewer steps left.
std::size_t count_conflicts(const std::vector<Path>& paths);

// Sum of costs: total time steps all robots spend before parking for good.
int sum_of_costs(const std::vector<Path>& paths);

}  // namespace cfp
