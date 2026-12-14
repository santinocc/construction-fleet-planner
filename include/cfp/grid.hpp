#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

namespace cfp {

// A cell on the site grid. x = column (0 = left), y = row (0 = top),
// the same orientation as the text map, so files and code agree.
struct Cell {
  int x = 0;
  int y = 0;
};

inline bool operator==(Cell a, Cell b) { return a.x == b.x && a.y == b.y; }
inline bool operator!=(Cell a, Cell b) { return !(a == b); }
// Ordering so Cell can be a key in std::map / std::set.
inline bool operator<(Cell a, Cell b) { return a.y != b.y ? a.y < b.y : a.x < b.x; }

// Hash so Cell can be a key in std::unordered_map / std::unordered_set.
struct CellHash {
  std::size_t operator()(Cell c) const noexcept {
    // Pack two 32-bit ints into one 64-bit value, then hash that.
    const auto packed = (static_cast<std::uint64_t>(static_cast<std::uint32_t>(c.x)) << 32) |
                        static_cast<std::uint32_t>(c.y);
    return std::hash<std::uint64_t>{}(packed);
  }
};

// Occupancy grid for a construction site: each cell is free or blocked
// (crane base, material laydown, excavation...). 4-connected, unit cost.
class Grid {
 public:
  // Creates a width x height grid with every cell free.
  // Throws std::invalid_argument if width or height is not positive.
  Grid(int width, int height);

  int width() const { return width_; }
  int height() const { return height_; }

  bool in_bounds(Cell c) const {
    return c.x >= 0 && c.y >= 0 && c.x < width_ && c.y < height_;
  }
  // True if the cell is inside the grid and not an obstacle.
  bool is_free(Cell c) const { return in_bounds(c) && blocked_[index(c)] == 0; }

  // Marks a cell as obstacle (or clears it). Throws std::out_of_range.
  void set_blocked(Cell c, bool blocked = true);

  // Free 4-connected neighbours of c, in the fixed order: up, right, down, left.
  // A fixed order makes search results reproducible across runs and machines.
  std::vector<Cell> neighbors(Cell c) const;

  // Row-major index, handy for flat arrays (g-scores, parents) in search code.
  // Precondition: in_bounds(c).
  std::size_t index(Cell c) const {
    return static_cast<std::size_t>(c.y) * static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(c.x);
  }
  // Inverse of index(): the cell stored at a row-major index.
  Cell cell_at(std::size_t i) const {
    return {static_cast<int>(i % static_cast<std::size_t>(width_)),
            static_cast<int>(i / static_cast<std::size_t>(width_))};
  }
  std::size_t cell_count() const { return blocked_.size(); }
  std::size_t free_cell_count() const;

 private:
  int width_;
  int height_;
  // uint8_t rather than vector<bool>: vector<bool> is a bit-packed proxy
  // container, slower to access and awkward to take references into.
  std::vector<std::uint8_t> blocked_;
};

}  // namespace cfp
