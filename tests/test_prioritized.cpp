// Tests for step 5: "blocked from" constraints and the prioritized planning
// baseline that CBS is benchmarked against.
#include <gtest/gtest.h>

#include <algorithm>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

#include "cfp/cbs.hpp"
#include "cfp/conflicts.hpp"
#include "cfp/constraints.hpp"
#include "cfp/prioritized.hpp"
#include "cfp/space_time_astar.hpp"

using cfp::Cell;
using cfp::ConstraintSet;
using cfp::Grid;
using cfp::Path;
using cfp::RobotTask;

namespace {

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

// A 7-long corridor with one side pocket under x=5:
//   .......
//   #####.#
Grid CorridorWithPocket() {
  Grid g(7, 2);
  for (int x = 0; x < 7; ++x)
    if (x != 5) g.set_blocked({x, 1});
  return g;
}

}  // namespace

TEST(Constraints, BlockedFromHoldsForever) {
  ConstraintSet cs;
  cs.add_blocked_from({2, 3}, 5);
  EXPECT_FALSE(cs.blocks_vertex({2, 3}, 4));
  EXPECT_TRUE(cs.blocks_vertex({2, 3}, 5));
  EXPECT_TRUE(cs.blocks_vertex({2, 3}, 1000000));
  EXPECT_FALSE(cs.blocks_vertex({3, 3}, 5));
  EXPECT_EQ(cs.last_vertex_time({2, 3}), ConstraintSet::kNever);
  EXPECT_EQ(cs.max_time(), 5);
  EXPECT_FALSE(cs.empty());
}

TEST(SpaceTimeAStar, PassesAParkedCellOnlyBeforeItIsTaken) {
  Grid g(5, 1);  // .....  robot goes 0 -> 4 through x=2
  ConstraintSet early, late;
  early.add_blocked_from({2, 0}, 1);  // taken before we can get there
  late.add_blocked_from({2, 0}, 3);   // we pass at t=2, just in time
  EXPECT_FALSE(cfp::space_time_astar(g, {0, 0}, {4, 0}, early).found);
  const auto r = cfp::space_time_astar(g, {0, 0}, {4, 0}, late);
  ASSERT_TRUE(r.found);
  EXPECT_EQ(r.path.size(), 5u);
}

TEST(SpaceTimeAStar, GoalTakenForGoodIsNotFoundWithoutSearching) {
  Grid g(5, 1);
  ConstraintSet cs;
  cs.add_blocked_from({4, 0}, 100);
  const auto r = cfp::space_time_astar(g, {0, 0}, {4, 0}, cs);
  EXPECT_FALSE(r.found);
  EXPECT_EQ(r.expanded, 0u);
}

TEST(Prioritized, SingleRobotIsItsShortestPath) {
  Grid g(6, 4);
  const std::vector<RobotTask> robots{{"r0", {0, 0}, {5, 3}}};
  const auto r = cfp::prioritized_planning(g, robots);
  ASSERT_TRUE(r.solved);
  EXPECT_EQ(r.sum_of_costs, 8);
}

TEST(Prioritized, CrossingRobotsAreCollisionFree) {
  Grid g(5, 5);
  const std::vector<RobotTask> robots{{"r0", {0, 2}, {4, 2}}, {"r1", {2, 0}, {2, 4}}};
  const auto r = cfp::prioritized_planning(g, robots);
  ASSERT_TRUE(r.solved);
  EXPECT_TRUE(IsValidPlan(g, robots, r.paths));
  EXPECT_EQ(r.sum_of_costs, 9);  // one robot waits or detours once
}

// The classic failure: r0 is planned first and parks on its goal in the
// corridor at t=3, before r1 can get past. Prioritized planning never
// revisits r0's choice, so r1 has no path. CBS finds the plan where r0 waits
// in the pocket until r1 has gone by.
TEST(Prioritized, EarlyParkerBlocksALaterRobotButCbsSolvesIt) {
  const Grid g = CorridorWithPocket();
  const std::vector<RobotTask> robots{{"r0", {5, 1}, {3, 0}}, {"r1", {0, 0}, {6, 0}}};
  const auto pp = cfp::prioritized_planning(g, robots);
  EXPECT_FALSE(pp.solved);
  EXPECT_EQ(pp.failed_robot, 1);

  const auto cbs = cfp::cbs(g, robots);
  ASSERT_TRUE(cbs.solved);
  EXPECT_TRUE(IsValidPlan(g, robots, cbs.paths));
  EXPECT_EQ(cbs.sum_of_costs, 14);  // r1: 6 moves; r0: waits 5, then 3 moves

  // The same robots in the other order work: order is everything here.
  const std::vector<RobotTask> swapped{robots[1], robots[0]};
  const auto pp2 = cfp::prioritized_planning(g, swapped);
  ASSERT_TRUE(pp2.solved);
  EXPECT_EQ(pp2.sum_of_costs, 14);
}

TEST(Prioritized, ThrowsOnBadRobot) {
  Grid g(3, 3);
  g.set_blocked({1, 1});
  EXPECT_THROW(cfp::prioritized_planning(g, {{"r0", {1, 1}, {0, 0}}}), std::invalid_argument);
}

// On random small sites: every plan prioritized planning returns is valid,
// and it never beats CBS, which is optimal.
TEST(Prioritized, ValidAndNeverCheaperThanCbsOnRandomSites) {
  std::mt19937 rng(5);
  std::uniform_real_distribution<double> unit(0.0, 1.0);
  int both = 0, pp_failed_cbs_solved = 0, pp_costlier = 0;
  for (int trial = 0; trial < 150; ++trial) {
    const int w = 5 + static_cast<int>(unit(rng) * 3), h = 5 + static_cast<int>(unit(rng) * 3);
    Grid g(w, h);
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x)
        if (unit(rng) < 0.2) g.set_blocked({x, y});
    std::vector<Cell> free;
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x)
        if (g.is_free({x, y})) free.push_back({x, y});
    const std::size_t k = 3 + static_cast<std::size_t>(unit(rng) * 3);  // 3..5 robots
    if (free.size() < 2 * k) continue;
    std::shuffle(free.begin(), free.end(), rng);
    std::vector<Cell> goals(free.begin(), free.end());
    std::shuffle(goals.begin(), goals.end(), rng);
    std::vector<RobotTask> robots;
    for (std::size_t i = 0; i < k; ++i) robots.push_back({"r" + std::to_string(i), free[i], goals[i]});

    SCOPED_TRACE("trial " + std::to_string(trial));
    const auto pp = cfp::prioritized_planning(g, robots);
    cfp::CbsOptions opt;
    opt.max_expansions = 20000;
    const auto cbs = cfp::cbs(g, robots, opt);
    if (pp.solved) EXPECT_TRUE(IsValidPlan(g, robots, pp.paths));
    if (pp.solved && cbs.solved) {
      ++both;
      EXPECT_GE(pp.sum_of_costs, cbs.sum_of_costs);
      if (pp.sum_of_costs > cbs.sum_of_costs) ++pp_costlier;
    }
    if (!pp.solved && cbs.solved) ++pp_failed_cbs_solved;
  }
  EXPECT_GT(both, 60);
  std::cout << "[ info ] both solved " << both << ", prioritized costlier " << pp_costlier
            << ", prioritized failed where CBS solved " << pp_failed_cbs_solved << "\n";
}
