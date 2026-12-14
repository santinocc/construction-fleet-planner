// Tests for step 3: constraints and space-time A*.
#include <gtest/gtest.h>

#include <cstdlib>
#include <queue>
#include <random>
#include <set>
#include <stdexcept>
#include <tuple>
#include <vector>

#include "cfp/astar.hpp"
#include "cfp/constraints.hpp"
#include "cfp/space_time_astar.hpp"

using cfp::Cell;
using cfp::ConstraintSet;
using cfp::EdgeConstraint;
using cfp::Grid;
using cfp::Path;
using cfp::VertexConstraint;

namespace {

// Valid timed path: starts at start, ends at goal, each step is a wait or a
// 4-connected move onto a free cell, and no constraint is broken.
::testing::AssertionResult IsValidTimedPath(const Grid& g, const Path& p, Cell start, Cell goal,
                                            const ConstraintSet& cs) {
  if (p.empty()) return ::testing::AssertionFailure() << "path is empty";
  if (p.front() != start) return ::testing::AssertionFailure() << "does not begin at start";
  if (p.back() != goal) return ::testing::AssertionFailure() << "does not end at goal";
  for (std::size_t t = 0; t < p.size(); ++t) {
    const int ti = static_cast<int>(t);
    if (!g.is_free(p[t])) return ::testing::AssertionFailure() << "t=" << t << " not a free cell";
    if (cs.blocks_vertex(p[t], ti)) return ::testing::AssertionFailure() << "t=" << t << " breaks a vertex constraint";
    if (t > 0) {
      const int step = std::abs(p[t].x - p[t - 1].x) + std::abs(p[t].y - p[t - 1].y);
      if (step > 1) return ::testing::AssertionFailure() << "t=" << t << " jumps more than one cell";
      if (step == 1 && cs.blocks_edge(p[t - 1], p[t], ti)) {
        return ::testing::AssertionFailure() << "t=" << t << " breaks an edge constraint";
      }
    }
  }
  // Must be able to stay at the goal forever afterwards.
  if (cs.last_vertex_time(goal) >= static_cast<int>(p.size()) - 1) {
    return ::testing::AssertionFailure() << "goal is constrained after arrival";
  }
  return ::testing::AssertionSuccess();
}

// Reference answer: plain BFS over (cell, time) states. Every step costs 1,
// so the first time BFS reaches a finishing state it has the optimal arrival
// time. Slow but easy to trust.
int BfsArrivalTime(const Grid& g, Cell start, Cell goal, const ConstraintSet& cs, int max_time) {
  if (cs.blocks_vertex(start, 0)) return -1;
  std::set<std::tuple<int, int, int>> seen{{start.x, start.y, 0}};
  std::queue<std::tuple<Cell, int>> q;
  q.push({start, 0});
  while (!q.empty()) {
    auto [c, t] = q.front();
    q.pop();
    if (c == goal && t > cs.last_vertex_time(goal)) return t;
    if (t == max_time) continue;
    std::vector<Cell> next = g.neighbors(c);
    next.push_back(c);
    for (Cell n : next) {
      if (cs.blocks_vertex(n, t + 1)) continue;
      if (n != c && cs.blocks_edge(c, n, t + 1)) continue;
      if (seen.insert({n.x, n.y, t + 1}).second) q.push({n, t + 1});
    }
  }
  return -1;
}

// A 1-wide corridor of length n along row 0: (0,0) .. (n-1,0).
Grid Corridor(int n) { return Grid(n, 1); }

}  // namespace

// ---- ConstraintSet ----
TEST(Constraints, StoresAndFindsConstraints) {
  ConstraintSet cs;
  EXPECT_TRUE(cs.empty());
  EXPECT_EQ(cs.max_time(), -1);
  cs.add(VertexConstraint{{2, 3}, 5});
  cs.add(EdgeConstraint{{1, 1}, {2, 1}, 7});
  EXPECT_TRUE(cs.blocks_vertex({2, 3}, 5));
  EXPECT_FALSE(cs.blocks_vertex({2, 3}, 4));
  EXPECT_FALSE(cs.blocks_vertex({3, 2}, 5));
  EXPECT_TRUE(cs.blocks_edge({1, 1}, {2, 1}, 7));
  EXPECT_FALSE(cs.blocks_edge({2, 1}, {1, 1}, 7));  // edges are directed
  EXPECT_FALSE(cs.blocks_edge({1, 1}, {2, 1}, 6));
  EXPECT_EQ(cs.max_time(), 7);
  EXPECT_EQ(cs.size(), 2u);
}

TEST(Constraints, TracksLastVertexTimePerCell) {
  ConstraintSet cs;
  EXPECT_EQ(cs.last_vertex_time({0, 0}), -1);
  cs.add(VertexConstraint{{0, 0}, 3});
  cs.add(VertexConstraint{{0, 0}, 9});
  cs.add(VertexConstraint{{0, 0}, 4});
  EXPECT_EQ(cs.last_vertex_time({0, 0}), 9);
}

// ---- distance map ----
TEST(DistanceMap, MatchesBfsAndMarksUnreachable) {
  Grid g(4, 3);
  g.set_blocked({1, 0});
  g.set_blocked({1, 1});
  g.set_blocked({1, 2});  // full wall at x=1
  const auto d = cfp::distance_map(g, {3, 2});
  EXPECT_EQ(d[g.index({3, 2})], 0);
  EXPECT_EQ(d[g.index({2, 0})], 3);
  EXPECT_EQ(d[g.index({0, 0})], -1);  // other side of the wall
}

// ---- space-time A* ----
TEST(SpaceTimeAStar, NoConstraintsMatchesStaticAStar) {
  std::mt19937 rng(7);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  for (int trial = 0; trial < 100; ++trial) {
    Grid g(12, 9);
    for (int y = 0; y < 9; ++y)
      for (int x = 0; x < 12; ++x)
        if (unit(rng) < 0.25) g.set_blocked({x, y});
    const Cell s{0, 0}, t{11, 8};
    g.set_blocked(s, false);
    g.set_blocked(t, false);
    const auto plain = cfp::astar(g, s, t);
    const auto timed = cfp::space_time_astar(g, s, t, ConstraintSet{});
    ASSERT_EQ(plain.found, timed.found) << "trial " << trial;
    if (plain.found) EXPECT_EQ(plain.path.size(), timed.path.size()) << "trial " << trial;
  }
}

TEST(SpaceTimeAStar, VertexConstraintForcesAWait) {
  // Corridor (0,0)..(4,0). Without constraints: 4 moves, at (2,0) at t=2.
  // Forbid (2,0) at t=2: the only option in a corridor is to wait once.
  const Grid g = Corridor(5);
  ConstraintSet cs;
  cs.add(VertexConstraint{{2, 0}, 2});
  const auto r = cfp::space_time_astar(g, {0, 0}, {4, 0}, cs);
  ASSERT_TRUE(r.found);
  EXPECT_TRUE(IsValidTimedPath(g, r.path, {0, 0}, {4, 0}, cs));
  EXPECT_EQ(r.path.size() - 1, 5u);  // 4 moves + 1 wait
}

TEST(SpaceTimeAStar, EdgeConstraintForcesAWait) {
  const Grid g = Corridor(5);
  ConstraintSet cs;
  cs.add(EdgeConstraint{{1, 0}, {2, 0}, 2});  // can't cross 1->2 during t=1..2
  const auto r = cfp::space_time_astar(g, {0, 0}, {4, 0}, cs);
  ASSERT_TRUE(r.found);
  EXPECT_TRUE(IsValidTimedPath(g, r.path, {0, 0}, {4, 0}, cs));
  EXPECT_EQ(r.path.size() - 1, 5u);
}

TEST(SpaceTimeAStar, DetoursWhenThatIsFasterThanWaiting) {
  // Open 5x3 grid. The goal row's middle cell is blocked for a long time,
  // so going around (2 extra moves) beats waiting (many steps).
  Grid g(5, 3);
  ConstraintSet cs;
  for (int t = 0; t <= 10; ++t) cs.add(VertexConstraint{{2, 1}, t});
  const auto r = cfp::space_time_astar(g, {0, 1}, {4, 1}, cs);
  ASSERT_TRUE(r.found);
  EXPECT_TRUE(IsValidTimedPath(g, r.path, {0, 1}, {4, 1}, cs));
  EXPECT_EQ(r.path.size() - 1, 6u);
}

TEST(SpaceTimeAStar, CanOnlyFinishOnceGoalIsFreeForever) {
  // Reaching (4,0) on a 5x2 grid takes 4 moves, but the goal is forbidden at
  // t=6. The robot must not be there at t=6, so it arrives, steps aside and
  // comes back: optimal arrival is t=7.
  Grid g(5, 2);
  ConstraintSet cs;
  cs.add(VertexConstraint{{4, 0}, 6});
  const auto r = cfp::space_time_astar(g, {0, 0}, {4, 0}, cs);
  ASSERT_TRUE(r.found);
  EXPECT_TRUE(IsValidTimedPath(g, r.path, {0, 0}, {4, 0}, cs));
  EXPECT_EQ(r.path.size() - 1, 7u);
}

TEST(SpaceTimeAStar, StartForbiddenAtTimeZeroIsNotFound) {
  const Grid g = Corridor(3);
  ConstraintSet cs;
  cs.add(VertexConstraint{{0, 0}, 0});
  EXPECT_FALSE(cfp::space_time_astar(g, {0, 0}, {2, 0}, cs).found);
}

TEST(SpaceTimeAStar, UnreachableGoalIsNotFoundWithoutSearching) {
  Grid g(3, 3);
  g.set_blocked({1, 0});
  g.set_blocked({1, 1});
  g.set_blocked({1, 2});
  const auto r = cfp::space_time_astar(g, {0, 0}, {2, 2}, ConstraintSet{});
  EXPECT_FALSE(r.found);
  EXPECT_EQ(r.expanded, 0u);  // the distance map already proves it
}

TEST(SpaceTimeAStar, ThrowsOnInvalidStartOrGoal) {
  Grid g(3, 3);
  g.set_blocked({1, 1});
  EXPECT_THROW(cfp::space_time_astar(g, {1, 1}, {2, 2}, ConstraintSet{}), std::invalid_argument);
  EXPECT_THROW(cfp::space_time_astar(g, {0, 0}, {3, 0}, ConstraintSet{}), std::invalid_argument);
}

TEST(SpaceTimeAStar, UsesPrecomputedHeuristic) {
  Grid g(6, 6);
  const auto h = cfp::distance_map(g, {5, 5});
  cfp::SpaceTimeOptions opt;
  opt.heuristic = &h;
  const auto r = cfp::space_time_astar(g, {0, 0}, {5, 5}, ConstraintSet{}, opt);
  ASSERT_TRUE(r.found);
  EXPECT_EQ(r.path.size() - 1, 10u);
}

// The strongest test: random grids with random constraints, checked against
// a brute-force BFS over (cell, time). Same arrival time, valid path.
TEST(SpaceTimeAStar, MatchesBruteForceWithRandomConstraints) {
  std::mt19937 rng(2026);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  for (int trial = 0; trial < 200; ++trial) {
    const int w = 3 + static_cast<int>(unit(rng) * 6);
    const int h = 3 + static_cast<int>(unit(rng) * 6);
    Grid g(w, h);
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x)
        if (unit(rng) < 0.2) g.set_blocked({x, y});
    std::uniform_int_distribution<int> xd(0, w - 1), yd(0, h - 1), td(1, 12);
    const Cell start{xd(rng), yd(rng)};
    const Cell goal{xd(rng), yd(rng)};
    g.set_blocked(start, false);
    g.set_blocked(goal, false);

    ConstraintSet cs;
    const int n_constraints = static_cast<int>(unit(rng) * 15);
    for (int i = 0; i < n_constraints; ++i) {
      const Cell c{xd(rng), yd(rng)};
      if (unit(rng) < 0.6) {
        cs.add(VertexConstraint{c, td(rng)});
      } else {
        const auto nb = g.neighbors(c);
        if (!nb.empty()) cs.add(EdgeConstraint{c, nb[static_cast<std::size_t>(unit(rng) * nb.size()) % nb.size()], td(rng)});
      }
    }

    const int horizon = cs.max_time() + static_cast<int>(g.free_cell_count()) + 1;
    const int expected = BfsArrivalTime(g, start, goal, cs, horizon);
    const auto r = cfp::space_time_astar(g, start, goal, cs);
    SCOPED_TRACE("trial " + std::to_string(trial));
    if (expected < 0) {
      EXPECT_FALSE(r.found);
    } else {
      ASSERT_TRUE(r.found);
      EXPECT_TRUE(IsValidTimedPath(g, r.path, start, goal, cs));
      EXPECT_EQ(static_cast<int>(r.path.size()) - 1, expected);
    }
  }
}
