#include "cfp/grid.hpp"

#include <algorithm>
#include <array>
#include <stdexcept>

namespace cfp {

Grid::Grid(int width, int height) : width_(width), height_(height) {
  if (width <= 0 || height <= 0) {
    throw std::invalid_argument("Grid: width and height must be positive");
  }
  blocked_.assign(static_cast<std::size_t>(width) * static_cast<std::size_t>(height), 0);
}

void Grid::set_blocked(Cell c, bool blocked) {
  if (!in_bounds(c)) {
    throw std::out_of_range("Grid::set_blocked: cell outside the grid");
  }
  blocked_[index(c)] = blocked ? 1 : 0;
}

std::vector<Cell> Grid::neighbors(Cell c) const {
  static constexpr std::array<Cell, 4> kMoves{{{0, -1}, {1, 0}, {0, 1}, {-1, 0}}};
  std::vector<Cell> out;
  out.reserve(kMoves.size());
  for (const Cell d : kMoves) {
    const Cell n{c.x + d.x, c.y + d.y};
    if (is_free(n)) out.push_back(n);
  }
  return out;
}

std::size_t Grid::free_cell_count() const {
  return static_cast<std::size_t>(std::count(blocked_.begin(), blocked_.end(), 0));
}

}  // namespace cfp
