// Space-time A*: the low-level planner for Conflict-Based Search.
// Design notes and the reasoning behind each choice: docs/03-space-time-astar.md
#include "cfp/space_time_astar.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <queue>
#include <stdexcept>
#include <unordered_set>

namespace cfp {

std::vector<int> distance_map(const Grid& grid, Cell goal) {
  std::vector<int> dist(grid.cell_count(), -1);
  if (!grid.is_free(goal)) return dist;
  std::queue<Cell> frontier;
  dist[grid.index(goal)] = 0;
  frontier.push(goal);
  while (!frontier.empty()) {
    const Cell c = frontier.front();
    frontier.pop();
    for (const Cell n : grid.neighbors(c)) {
      if (dist[grid.index(n)] == -1) {
        dist[grid.index(n)] = dist[grid.index(c)] + 1;
        frontier.push(n);
      }
    }
  }
  return dist;
}

namespace {

// Search states live in one pool; the open list stores indices into it.
// Keeping parents as indices (not pointers) stays valid when the pool grows.
struct Node {
  std::size_t cell_idx;
  int time;           // also g: every step, move or wait, costs 1
  int f;              // time + exact remaining distance
  std::size_t parent; // index in the pool, kNoParent for the start
};

constexpr std::size_t kNoParent = static_cast<std::size_t>(-1);

}  // namespace

SearchResult space_time_astar(const Grid& grid, Cell start, Cell goal,
                              const ConstraintSet& constraints, SpaceTimeOptions options) {
  if (!grid.is_free(start)) throw std::invalid_argument("space_time_astar: start is outside the grid or blocked");
  if (!grid.is_free(goal)) throw std::invalid_argument("space_time_astar: goal is outside the grid or blocked");

  std::vector<int> owned_heuristic;
  if (options.heuristic == nullptr) owned_heuristic = distance_map(grid, goal);
  const std::vector<int>& h = options.heuristic ? *options.heuristic : owned_heuristic;

  SearchResult result;
  const int h_start = h[grid.index(start)];
  // Static check first: if the goal can't be reached at all, no amount of
  // waiting helps. Also covers a start forbidden at time 0.
  if (h_start < 0 || constraints.blocks_vertex(start, 0)) return result;

  // Time horizon. After the last constraint nothing changes, and from any
  // reachable cell the goal is at most (free cells - 1) moves away, so if a
  // plan exists, one finishes by this time. It keeps the search finite even
  // though "wait" means time could grow forever.
  const int max_time = options.max_time >= 0
                           ? options.max_time
                           : constraints.max_time() + static_cast<int>(grid.free_cell_count()) + 1;
  const int goal_free_after = constraints.last_vertex_time(goal);
  // Someone parks on our goal for good: we could never stay there.
  if (goal_free_after == ConstraintSet::kNever) return result;

  std::vector<Node> pool;
  // Same ordering as step 2: lowest f first, then larger time (further along).
  auto comes_out_later = [&pool](std::size_t a, std::size_t b) {
    if (pool[a].f != pool[b].f) return pool[a].f > pool[b].f;
    return pool[a].time < pool[b].time;
  };
  std::priority_queue<std::size_t, std::vector<std::size_t>, decltype(comes_out_later)> open(comes_out_later);

  // In space-time, g always equals time, so a state (cell, t) can only ever be
  // reached with one cost. A "seen" set replaces the g-score array: the first
  // time a state is pushed is the only time it needs to be.
  std::unordered_set<std::uint64_t> seen;
  const auto key = [&grid](std::size_t cell_idx, int t) {
    return static_cast<std::uint64_t>(t) * grid.cell_count() + cell_idx;
  };

  pool.push_back({grid.index(start), 0, h_start, kNoParent});
  seen.insert(key(pool.back().cell_idx, 0));
  open.push(0);

  while (!open.empty()) {
    const std::size_t node_id = open.top();
    open.pop();
    const Node node = pool[node_id];  // copy: pool may reallocate below
    ++result.expanded;

    if (node.cell_idx == grid.index(goal) && node.time > goal_free_after) {
      for (std::size_t i = node_id; i != kNoParent; i = pool[i].parent) {
        result.path.push_back(grid.cell_at(pool[i].cell_idx));
      }
      std::reverse(result.path.begin(), result.path.end());
      result.found = true;
      return result;
    }

    const Cell here = grid.cell_at(node.cell_idx);
    const int next_time = node.time + 1;
    // Successors: the 4 moves plus waiting in place.
    std::vector<Cell> options_next = grid.neighbors(here);
    options_next.push_back(here);
    for (const Cell next : options_next) {
      const std::size_t next_idx = grid.index(next);
      const int f = next_time + h[next_idx];
      if (f > max_time) continue;  // can't finish within the horizon
      if (constraints.blocks_vertex(next, next_time)) continue;
      if (next != here && constraints.blocks_edge(here, next, next_time)) continue;
      if (!seen.insert(key(next_idx, next_time)).second) continue;
      pool.push_back({next_idx, next_time, f, node_id});
      open.push(pool.size() - 1);
    }
  }
  return result;  // no plan within the horizon respects the constraints
}

}  // namespace cfp
