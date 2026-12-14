// A* for one robot on a static, 4-connected, unit-cost grid.
// Design notes and the reasoning behind each choice: docs/02-astar.md
#include "cfp/astar.hpp"

#include <algorithm>
#include <cstdlib>
#include <limits>
#include <queue>
#include <stdexcept>
#include <vector>

namespace cfp {

int manhattan(Cell a, Cell b) { return std::abs(a.x - b.x) + std::abs(a.y - b.y); }

namespace {

constexpr int kUnreached = std::numeric_limits<int>::max();
constexpr std::size_t kNoParent = std::numeric_limits<std::size_t>::max();

// One entry in the open list. We store the g used when it was pushed so we
// can tell later whether a better route to the same cell was found since.
struct OpenEntry {
  int f;            // g + h: estimated total cost through this cell
  int g;            // cost from start to this cell when pushed
  std::size_t idx;  // grid.index(cell)
};

// std::priority_queue pops the "largest" element, so this comparator says
// when `a` should come out AFTER `b`:
//  - higher f comes out later (we want the lowest f first);
//  - on equal f, lower g comes out later. Preferring the higher g means
//    preferring the entry that is further along its path, so the search
//    runs straight at the goal instead of widening across all ties.
struct ComesOutLater {
  bool operator()(const OpenEntry& a, const OpenEntry& b) const {
    if (a.f != b.f) return a.f > b.f;
    return a.g < b.g;
  }
};

}  // namespace

SearchResult astar(const Grid& grid, Cell start, Cell goal) {
  // Invalid input is a caller error, not a search result (docs/01).
  if (!grid.is_free(start)) throw std::invalid_argument("astar: start is outside the grid or blocked");
  if (!grid.is_free(goal)) throw std::invalid_argument("astar: goal is outside the grid or blocked");

  // Flat arrays indexed by grid.index(cell): O(1) access, one allocation each,
  // no hashing. Memory is O(W*H) even if the search touches few cells; for a
  // site-sized grid that is a few hundred KB at most.
  std::vector<int> g_score(grid.cell_count(), kUnreached);
  std::vector<std::size_t> parent(grid.cell_count(), kNoParent);
  std::priority_queue<OpenEntry, std::vector<OpenEntry>, ComesOutLater> open;

  SearchResult result;
  const std::size_t start_idx = grid.index(start);
  const std::size_t goal_idx = grid.index(goal);
  g_score[start_idx] = 0;
  open.push({manhattan(start, goal), 0, start_idx});

  while (!open.empty()) {
    const OpenEntry current = open.top();
    open.pop();

    // Lazy deletion: priority_queue can't lower a key in place, so when we
    // find a cheaper route we push a new entry and leave the old one. When the
    // old one surfaces its g is worse than the best known, so we skip it.
    if (current.g > g_score[current.idx]) continue;

    ++result.expanded;

    // Stop when the goal is POPPED, not when first pushed: only then is its g
    // guaranteed to be the lowest possible (every cheaper f was handled first).
    if (current.idx == goal_idx) {
      for (std::size_t i = goal_idx; i != kNoParent; i = parent[i]) {
        result.path.push_back(grid.cell_at(i));
      }
      std::reverse(result.path.begin(), result.path.end());
      result.found = true;
      return result;
    }

    const Cell cell = grid.cell_at(current.idx);
    for (const Cell next : grid.neighbors(cell)) {
      const std::size_t next_idx = grid.index(next);
      const int tentative_g = current.g + 1;  // every move costs 1
      // Relax: only keep a route if it beats the best one we know.
      if (tentative_g < g_score[next_idx]) {
        g_score[next_idx] = tentative_g;
        parent[next_idx] = current.idx;
        open.push({tentative_g + manhattan(next, goal), tentative_g, next_idx});
      }
    }
  }

  return result;  // open list empty: every reachable cell tried, no path
}

}  // namespace cfp
