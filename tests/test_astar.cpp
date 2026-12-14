// Tests for step 2. They fail until src/astar.cpp is implemented.
#include <gtest/gtest.h>

#include <cstdlib>
#include <queue>
#include <random>
#include <stdexcept>
#include <vector>

#include "cfp/astar.hpp"

using cfp::Cell;
using cfp::Grid;
using cfp::Path;

namespace {

// A valid path starts at start, ends at goal, only uses free cells,
// and every step moves to a 4-connected neighbour.
::testing::AssertionResult IsValidPath(const Grid& g, const Path& p, Cell start, Cell goal) {
  if (p.empty()) return ::testing::AssertionFailure() << "path is empty";
  if (p.front() != start) return ::testing::AssertionFailure() << "path does not begin at start";
  if (p.back() != goal) return ::testing::AssertionFailure() << "path does not end at goal";
  for (std::size_t i = 0; i < p.size(); ++i) {
    if (!g.is_free(p[i])) return ::testing::AssertionFailure() << "step " << i << " is not a free cell";
    if (i > 0 && std::abs(p[i].x - p[i - 1].x) + std::abs(p[i].y - p[i - 1].y) != 1) {
      return ::testing::AssertionFailure() << "step " << i << " is not a 4-connected move";
    }
  }
  return ::testing::AssertionSuccess();
}

// Reference answer: breadth-first search gives the true shortest distance
// on a unit-cost grid. Slower than A*, but simple enough to trust.
int BfsDistance(const Grid& g, Cell start, Cell goal) {
  std::vector<int> dist(g.cell_count(), -1);
  std::queue<Cell> q;
  dist[g.index(start)] = 0;
  q.push(start);
  while (!q.empty()) {
    const Cell c = q.front();
    q.pop();
    if (c == goal) return dist[g.index(c)];
    for (const Cell n : g.neighbors(c)) {
      if (dist[g.index(n)] == -1) {
        dist[g.index(n)] = dist[g.index(c)] + 1;
        q.push(n);
      }
    }
  }
  return -1;
}

}  // namespace

// ---- piece 1 ----
TEST(Manhattan, Basics) {
  EXPECT_EQ(cfp::manhattan({0, 0}, {0, 0}), 0);
  EXPECT_EQ(cfp::manhattan({0, 0}, {3, 4}), 7);
  EXPECT_EQ(cfp::manhattan({3, 4}, {0, 0}), 7);  // symmetric
  EXPECT_EQ(cfp::manhattan({-2, 5}, {1, 1}), 7);
}

// ---- piece 2 ----
TEST(AStar, ThrowsOnInvalidStartOrGoal) {
  Grid g(5, 5);
  g.set_blocked({2, 2});
  EXPECT_THROW(cfp::astar(g, {-1, 0}, {4, 4}), std::invalid_argument);  // start off grid
  EXPECT_THROW(cfp::astar(g, {0, 0}, {5, 0}), std::invalid_argument);   // goal off grid
  EXPECT_THROW(cfp::astar(g, {2, 2}, {4, 4}), std::invalid_argument);   // start blocked
  EXPECT_THROW(cfp::astar(g, {0, 0}, {2, 2}), std::invalid_argument);   // goal blocked
}

// ---- pieces 3 to 5 ----
TEST(AStar, StartEqualsGoal) {
  Grid g(3, 3);
  const auto r = cfp::astar(g, {1, 1}, {1, 1});
  ASSERT_TRUE(r.found);
  EXPECT_EQ(r.path, (Path{{1, 1}}));
}

TEST(AStar, StraightLineOnOpenGrid) {
  Grid g(20, 5);
  const auto r = cfp::astar(g, {0, 0}, {19, 0});
  ASSERT_TRUE(r.found);
  EXPECT_TRUE(IsValidPath(g, r.path, {0, 0}, {19, 0}));
  EXPECT_EQ(r.path.size(), 20u);  // 19 moves + the start cell
  // Only the 20 cells of row 0 have the minimum f-value, so a correct A*
  // never needs to expand more than those (and never counts stale entries).
  EXPECT_LE(r.expanded, 20u);
}

TEST(AStar, TieBreakingKeepsDiagonalSearchNarrow) {
  // On an open 20x20 grid, every cell in the rectangle between the corners
  // has the same f. Without tie-breaking A* could expand all 400 of them;
  // preferring higher g makes it walk straight to the goal.
  Grid g(20, 20);
  const auto r = cfp::astar(g, {0, 0}, {19, 19});
  ASSERT_TRUE(r.found);
  EXPECT_EQ(r.path.size() - 1, 38u);
  EXPECT_LE(r.expanded, 60u);
}

TEST(AStar, GoesAroundAWall) {
  // y0  .....
  // y1  .@.@.     S = start (2,2), G = goal (2,4).
  // y2  .@S@.     G is 2 cells below S, but the U-shaped wall forces a
  // y3  .@@@.     detour out the top and round the side: 10 moves.
  // y4  ..G..
  Grid g(5, 5);
  for (Cell c : {Cell{1, 1}, Cell{3, 1}, Cell{1, 2}, Cell{3, 2}, Cell{1, 3}, Cell{2, 3}, Cell{3, 3}}) {
    g.set_blocked(c);
  }
  const auto r = cfp::astar(g, {2, 2}, {2, 4});
  ASSERT_TRUE(r.found);
  EXPECT_TRUE(IsValidPath(g, r.path, {2, 2}, {2, 4}));
  EXPECT_EQ(r.path.size() - 1, 10u);
}

TEST(AStar, UnreachableGoalReturnsNotFound) {
  Grid g(5, 5);
  // Fence off the bottom-right corner (4,4).
  g.set_blocked({3, 4});
  g.set_blocked({4, 3});
  const auto r = cfp::astar(g, {0, 0}, {4, 4});
  EXPECT_FALSE(r.found);
  EXPECT_TRUE(r.path.empty());
  EXPECT_GT(r.expanded, 0u);
}

// The strongest test: on many random sites, A* must find a path exactly
// when BFS does, and it must be just as short (optimality).
TEST(AStar, MatchesBfsOnRandomSites) {
  std::mt19937 rng(42);  // fixed seed: failures are reproducible
  std::uniform_int_distribution<int> size_dist(2, 25);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  for (int trial = 0; trial < 300; ++trial) {
    const int w = size_dist(rng);
    const int h = size_dist(rng);
    Grid g(w, h);
    const double density = 0.35 * unit(rng);
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x)
        if (unit(rng) < density) g.set_blocked({x, y});
    std::uniform_int_distribution<int> xd(0, w - 1), yd(0, h - 1);
    const Cell s{xd(rng), yd(rng)};
    const Cell t{xd(rng), yd(rng)};
    g.set_blocked(s, false);
    g.set_blocked(t, false);

    const int expected = BfsDistance(g, s, t);
    const auto r = cfp::astar(g, s, t);
    SCOPED_TRACE("trial " + std::to_string(trial));
    if (expected < 0) {
      EXPECT_FALSE(r.found);
    } else {
      ASSERT_TRUE(r.found);
      EXPECT_TRUE(IsValidPath(g, r.path, s, t));
      EXPECT_EQ(static_cast<int>(r.path.size()) - 1, expected);
    }
  }
}
