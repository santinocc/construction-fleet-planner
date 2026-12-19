// Tests for step 4: conflict detection and Conflict-Based Search.
#include <gtest/gtest.h>

#include <cstdlib>
#include <functional>
#include <map>
#include <queue>
#include <random>
#include <algorithm>
#include <iostream>
#include <set>
#include <string>
#include <vector>

#include "cfp/cbs.hpp"
#include "cfp/conflicts.hpp"
#include "cfp/site.hpp"

using cfp::Cell;
using cfp::Conflict;
using cfp::Grid;
using cfp::Path;
using cfp::RobotTask;

namespace {

// Every path valid on its own, and no two robots ever collide.
::testing::AssertionResult IsValidPlan(const Grid& g, const std::vector<RobotTask>& robots,
                                       const std::vector<Path>& paths) {
  if (paths.size() != robots.size()) return ::testing::AssertionFailure() << "wrong number of paths";
  for (std::size_t i = 0; i < paths.size(); ++i) {
    const Path& p = paths[i];
    if (p.empty() || p.front() != robots[i].start || p.back() != robots[i].goal) {
      return ::testing::AssertionFailure() << "robot " << i << " path has wrong ends";
    }
    for (std::size_t t = 0; t < p.size(); ++t) {
      if (!g.is_free(p[t])) return ::testing::AssertionFailure() << "robot " << i << " hits an obstacle";
      if (t > 0 && std::abs(p[t].x - p[t - 1].x) + std::abs(p[t].y - p[t - 1].y) > 1) {
        return ::testing::AssertionFailure() << "robot " << i << " jumps at t=" << t;
      }
    }
  }
  if (const auto c = cfp::find_first_conflict(paths)) {
    return ::testing::AssertionFailure() << "robots " << c->a << " and " << c->b << " collide at t=" << c->time;
  }
  return ::testing::AssertionSuccess();
}

// Exact reference for tiny instances: Dijkstra over the JOINT state of all
// robots (every robot's cell + which robots have parked for good). Each step,
// every unparked robot moves or waits and costs 1; a robot on its goal may
// park for free and then stays there forever. Collisions are vertex and swap.
// The cheapest way to park everyone is the optimal sum of costs.
// Exponential in the number of robots, so only usable for 2-3 robots.
int JointOptimalSumOfCosts(const Grid& g, const std::vector<RobotTask>& robots) {
  const std::size_t k = robots.size();
  struct State {
    std::vector<Cell> pos;
    unsigned parked;
    bool operator<(const State& o) const {
      if (parked != o.parked) return parked < o.parked;
      return pos < o.pos;
    }
  };
  const unsigned all = (1u << k) - 1;
  std::map<State, int> best;
  using Item = std::pair<int, State>;
  auto cmp = [](const Item& a, const Item& b) { return a.first > b.first; };
  std::priority_queue<Item, std::vector<Item>, decltype(cmp)> pq(cmp);
  State s0{{}, 0};
  for (const auto& r : robots) s0.pos.push_back(r.start);
  best[s0] = 0;
  pq.push({0, s0});
  while (!pq.empty()) {
    auto [cost, s] = pq.top();
    pq.pop();
    if (best[s] < cost) continue;
    if (s.parked == all) return cost;
    const auto relax = [&](const State& n, int c) {
      auto it = best.find(n);
      if (it == best.end() || c < it->second) {
        best[n] = c;
        pq.push({c, n});
      }
    };
    // Park a robot that is on its goal (free).
    for (std::size_t i = 0; i < k; ++i) {
      if (!(s.parked & (1u << i)) && s.pos[i] == robots[i].goal) relax(State{s.pos, s.parked | (1u << i)}, cost);
    }
    // Joint move: each unparked robot picks a neighbour or waits.
    int active = 0;
    std::vector<std::vector<Cell>> choices(k);
    for (std::size_t i = 0; i < k; ++i) {
      if (s.parked & (1u << i)) {
        choices[i] = {s.pos[i]};
      } else {
        ++active;
        choices[i] = g.neighbors(s.pos[i]);
        choices[i].push_back(s.pos[i]);
      }
    }
    if (active == 0) continue;
    std::vector<Cell> next(k);
    std::function<void(std::size_t)> pick = [&](std::size_t i) {
      if (i == k) {
        for (std::size_t a = 0; a < k; ++a)
          for (std::size_t b = a + 1; b < k; ++b) {
            if (next[a] == next[b]) return;                                // vertex
            if (next[a] == s.pos[b] && next[b] == s.pos[a]) return;        // swap
          }
        relax(State{next, s.parked}, cost + active);
        return;
      }
      for (const Cell c : choices[i]) {
        next[i] = c;
        pick(i + 1);
      }
    };
    pick(0);
  }
  return -1;  // no plan parks every robot
}

}  // namespace

// ---- conflict detection ----
TEST(Conflicts, FindsVertexConflict) {
  const std::vector<Path> paths{{{0, 1}, {1, 1}, {2, 1}}, {{1, 0}, {1, 1}, {1, 2}}};
  const auto c = cfp::find_first_conflict(paths);
  ASSERT_TRUE(c.has_value());
  EXPECT_EQ(c->type, Conflict::Type::Vertex);
  EXPECT_EQ(c->cell, (Cell{1, 1}));
  EXPECT_EQ(c->time, 1);
}

TEST(Conflicts, FindsSwapAsEdgeConflict) {
  const std::vector<Path> paths{{{0, 0}, {1, 0}}, {{1, 0}, {0, 0}}};
  const auto c = cfp::find_first_conflict(paths);
  ASSERT_TRUE(c.has_value());
  EXPECT_EQ(c->type, Conflict::Type::Edge);
  EXPECT_EQ(c->time, 1);
  EXPECT_EQ(c->cell, (Cell{0, 0}));        // robot a moved from (0,0)
  EXPECT_EQ(c->other_cell, (Cell{1, 0}));  // to (1,0)
}

TEST(Conflicts, ParkedRobotStillBlocksItsGoal) {
  // Robot 0 parks at (1,0) at t=1; robot 1 drives through (1,0) at t=2.
  const std::vector<Path> paths{{{0, 0}, {1, 0}}, {{3, 0}, {2, 0}, {1, 0}, {0, 0}}};
  const auto c = cfp::find_first_conflict(paths);
  ASSERT_TRUE(c.has_value());
  EXPECT_EQ(c->type, Conflict::Type::Vertex);
  EXPECT_EQ(c->time, 2);
}

TEST(Conflicts, CountsAndSumOfCosts) {
  const std::vector<Path> clear{{{0, 0}, {1, 0}}, {{0, 2}, {1, 2}, {2, 2}}};
  EXPECT_FALSE(cfp::find_first_conflict(clear).has_value());
  EXPECT_EQ(cfp::count_conflicts(clear), 0u);
  EXPECT_EQ(cfp::sum_of_costs(clear), 3);
}

// ---- CBS ----
TEST(Cbs, SingleRobotIsItsShortestPath) {
  Grid g(6, 4);
  const std::vector<RobotTask> robots{{"r1", {0, 0}, {5, 3}}};
  const auto r = cfp::cbs(g, robots);
  ASSERT_TRUE(r.solved);
  EXPECT_EQ(r.sum_of_costs, 8);
  EXPECT_EQ(r.high_level_expanded, 1u);
}

TEST(Cbs, CrossingRobotsOneWaits) {
  // 3x3 open grid, robots cross in the middle at t=1. Cheapest fix: one waits
  // once (cost 2 + 3 = 5); a detour would cost 2 extra.
  Grid g(3, 3);
  const std::vector<RobotTask> robots{{"a", {0, 1}, {2, 1}}, {"b", {1, 0}, {1, 2}}};
  const auto r = cfp::cbs(g, robots);
  ASSERT_TRUE(r.solved);
  EXPECT_TRUE(IsValidPlan(g, robots, r.paths));
  EXPECT_EQ(r.sum_of_costs, 5);
}

TEST(Cbs, CorridorSwapUsesTheSidePocket) {
  // .....   Two robots swap ends of a corridor. The only place to pass is
  // @@.@@   the pocket at (2,1): one robot ducks in and lets the other by.
  Grid g(5, 2);
  for (int x : {0, 1, 3, 4}) g.set_blocked({x, 1});
  const std::vector<RobotTask> robots{{"a", {0, 0}, {4, 0}}, {"b", {4, 0}, {0, 0}}};
  const auto r = cfp::cbs(g, robots);
  ASSERT_TRUE(r.solved);
  EXPECT_TRUE(IsValidPlan(g, robots, r.paths));
  EXPECT_EQ(r.sum_of_costs, JointOptimalSumOfCosts(g, robots));
}

TEST(Cbs, ImpossibleSwapHitsTheLimit) {
  // A 1-wide corridor with no pocket: two robots can never pass. CBS can't
  // prove that by itself, so it stops at its expansion budget.
  Grid g(4, 1);
  const std::vector<RobotTask> robots{{"a", {0, 0}, {3, 0}}, {"b", {3, 0}, {0, 0}}};
  cfp::CbsOptions opt;
  opt.max_expansions = 200;
  const auto r = cfp::cbs(g, robots, opt);
  EXPECT_FALSE(r.solved);
  EXPECT_TRUE(r.hit_limit);
}

TEST(Cbs, UnreachableGoalFailsAtOnce) {
  Grid g(3, 3);
  for (int y = 0; y < 3; ++y) g.set_blocked({1, y});
  const std::vector<RobotTask> robots{{"a", {0, 0}, {2, 2}}};
  const auto r = cfp::cbs(g, robots);
  EXPECT_FALSE(r.solved);
  EXPECT_FALSE(r.hit_limit);
}

TEST(Cbs, ThrowsOnBadRobot) {
  Grid g(3, 3);
  g.set_blocked({1, 1});
  EXPECT_THROW(cfp::cbs(g, {{"a", {1, 1}, {2, 2}}}), std::invalid_argument);
}

TEST(Cbs, SolvesShippedSampleSites) {
  const std::string dir = CFP_MAPS_DIR;
  for (const char* name : {"/site_3robots.txt", "/site_5robots.txt"}) {
    const auto site = cfp::load_site_file(dir + name);
    const auto r = cfp::cbs(site.grid, site.robots);
    ASSERT_TRUE(r.solved) << name;
    EXPECT_TRUE(IsValidPlan(site.grid, site.robots, r.paths)) << name;
  }
}

// The strongest test: on many tiny random sites with 2 or 3 robots, CBS must
// match the exact joint-space optimum, and report "no plan" exactly when the
// joint search finds none.
TEST(Cbs, MatchesJointOptimumOnRandomTinySites) {
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  int solved_cases = 0, conflict_cases = 0;
  for (int trial = 0; trial < 150; ++trial) {
    const int w = 3 + static_cast<int>(unit(rng) * 2);  // 3..4
    const int h = 3 + static_cast<int>(unit(rng) * 2);
    Grid g(w, h);
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x)
        if (unit(rng) < 0.2) g.set_blocked({x, y});
    std::vector<Cell> free;
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x)
        if (g.is_free({x, y})) free.push_back({x, y});
    const std::size_t k = unit(rng) < 0.5 ? 2 : 3;
    if (free.size() < k + 1) continue;
    std::shuffle(free.begin(), free.end(), rng);
    std::vector<Cell> goals(free.begin(), free.end());
    std::shuffle(goals.begin(), goals.end(), rng);
    std::vector<RobotTask> robots;
    for (std::size_t i = 0; i < k; ++i) robots.push_back({"r" + std::to_string(i), free[i], goals[i]});

    const int expected = JointOptimalSumOfCosts(g, robots);
    // Default node budget. A few tiny cases are genuinely hard for CBS (e.g. a
    // robot parked on its goal in a dead end must step aside): one needs
    // about 41,000 tree nodes. See docs/04-cbs.md.
    // No time limit: only the node budget may stop the search, so the result
    // does not depend on the machine. Under AddressSanitizer the hard case
    // took longer than the default 30 s and the test failed.
    cfp::CbsOptions no_time_limit;
    no_time_limit.time_limit_s = 1e9;
    const auto r = cfp::cbs(g, robots, no_time_limit);
    SCOPED_TRACE("trial " + std::to_string(trial));
    if (expected < 0) {
      EXPECT_FALSE(r.solved);
    } else {
      ASSERT_TRUE(r.solved);
      EXPECT_TRUE(IsValidPlan(g, robots, r.paths));
      EXPECT_EQ(r.sum_of_costs, expected);
      ++solved_cases;
      if (r.high_level_expanded > 1) ++conflict_cases;
    }
  }
  // Make sure the random set really exercises conflicts, not just easy cases.
  EXPECT_GT(solved_cases, 80);
  EXPECT_GT(conflict_cases, 20);
  std::cout << "[ info ] solved " << solved_cases << ", needed conflict resolution " << conflict_cases << "\n";
}
