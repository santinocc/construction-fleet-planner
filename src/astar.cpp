// Step 2: Santino implements this file, one piece at a time.
// See docs/02-astar.md for the plan. Run: ctest --test-dir build -R AStar
#include "cfp/astar.hpp"

#include <stdexcept>

namespace cfp {

int manhattan(Cell a, Cell b) {
  // TODO(piece 1): return |a.x - b.x| + |a.y - b.y|
  (void)a;
  (void)b;
  return 0;
}

SearchResult astar(const Grid& grid, Cell start, Cell goal) {
  // TODO(piece 2): validate start and goal (throw std::invalid_argument)
  // TODO(piece 3): open list (priority queue ordered by f = g + h),
  //                g-scores and parent links in flat arrays sized grid.cell_count()
  // TODO(piece 4): main loop: pop best, skip stale entries, stop at goal,
  //                relax neighbours
  // TODO(piece 5): rebuild the path by following parent links back from goal
  (void)grid;
  (void)start;
  (void)goal;
  return {};
}

}  // namespace cfp
