#include <gtest/gtest.h>

#include <stdexcept>
#include <unordered_set>
#include <vector>

#include "cfp/grid.hpp"

using cfp::Cell;
using cfp::Grid;

TEST(Grid, RejectsNonPositiveSize) {
  EXPECT_THROW(Grid(0, 5), std::invalid_argument);
  EXPECT_THROW(Grid(5, -1), std::invalid_argument);
}

TEST(Grid, StartsAllFree) {
  Grid g(4, 3);
  EXPECT_EQ(g.cell_count(), 12u);
  EXPECT_EQ(g.free_cell_count(), 12u);
  EXPECT_TRUE(g.is_free({0, 0}));
  EXPECT_TRUE(g.is_free({3, 2}));
}

TEST(Grid, OutOfBoundsIsNeverFree) {
  Grid g(4, 3);
  EXPECT_FALSE(g.is_free({-1, 0}));
  EXPECT_FALSE(g.is_free({4, 0}));
  EXPECT_FALSE(g.is_free({0, 3}));
}

TEST(Grid, SetBlocked) {
  Grid g(4, 3);
  g.set_blocked({1, 1});
  EXPECT_FALSE(g.is_free({1, 1}));
  EXPECT_EQ(g.free_cell_count(), 11u);
  g.set_blocked({1, 1}, false);
  EXPECT_TRUE(g.is_free({1, 1}));
  EXPECT_THROW(g.set_blocked({9, 9}), std::out_of_range);
}

TEST(Grid, NeighborsInFixedOrder) {
  Grid g(3, 3);
  const std::vector<Cell> expected{{1, 0}, {2, 1}, {1, 2}, {0, 1}};  // up, right, down, left
  EXPECT_EQ(g.neighbors({1, 1}), expected);
}

TEST(Grid, NeighborsSkipObstaclesAndEdges) {
  Grid g(3, 3);
  g.set_blocked({1, 0});
  const std::vector<Cell> expected{{0, 1}};  // corner: up is off-grid, right is blocked
  EXPECT_EQ(g.neighbors({0, 0}), expected);
}

TEST(Grid, IndexIsRowMajor) {
  Grid g(5, 4);
  EXPECT_EQ(g.index({0, 0}), 0u);
  EXPECT_EQ(g.index({4, 0}), 4u);
  EXPECT_EQ(g.index({0, 1}), 5u);
  EXPECT_EQ(g.index({4, 3}), 19u);
  EXPECT_EQ(g.cell_at(19), (Cell{4, 3}));
  EXPECT_EQ(g.cell_at(g.index({2, 1})), (Cell{2, 1}));
}

TEST(Cell, HashAndOrderingWorkInContainers) {
  std::unordered_set<Cell, cfp::CellHash> cells;
  for (int x = 0; x < 50; ++x)
    for (int y = 0; y < 50; ++y) cells.insert({x, y});
  EXPECT_EQ(cells.size(), 2500u);
  EXPECT_TRUE((Cell{1, 0} < Cell{0, 1}));  // row-major order: y first
}
