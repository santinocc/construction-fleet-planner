#include "cfp/constraints.hpp"

#include <algorithm>

namespace cfp {
namespace {

// 16 bits each for x and y, 32 bits for time. Plenty for a site grid
// (up to 65535 cells per side) and any horizon we will search.
std::uint64_t pack(int x, int y, int t) {
  return (static_cast<std::uint64_t>(static_cast<std::uint16_t>(x)) << 48) |
         (static_cast<std::uint64_t>(static_cast<std::uint16_t>(y)) << 32) |
         static_cast<std::uint32_t>(t);
}

}  // namespace

std::uint64_t ConstraintSet::vertex_key(Cell c, int t) { return pack(c.x, c.y, t); }

std::uint64_t ConstraintSet::edge_key(Cell from, Cell to, int t) {
  // A move goes to one of 4 neighbours, so (from, direction, time) identifies
  // the edge. Layout: x 16 bits | y 16 bits | direction 2 bits | time 30 bits.
  const int dx = to.x - from.x;
  const int dy = to.y - from.y;
  const std::uint64_t dir = dy == -1 ? 0 : dx == 1 ? 1 : dy == 1 ? 2 : 3;
  return (static_cast<std::uint64_t>(static_cast<std::uint16_t>(from.x)) << 48) |
         (static_cast<std::uint64_t>(static_cast<std::uint16_t>(from.y)) << 32) | (dir << 30) |
         (static_cast<std::uint64_t>(t) & 0x3FFFFFFFu);
}

void ConstraintSet::add(VertexConstraint c) {
  vertex_.insert(vertex_key(c.cell, c.time));
  auto [it, inserted] = last_vertex_time_.try_emplace(c.cell, c.time);
  if (!inserted) it->second = std::max(it->second, c.time);
  max_time_ = std::max(max_time_, c.time);
}

void ConstraintSet::add(EdgeConstraint c) {
  edge_.insert(edge_key(c.from, c.to, c.time));
  max_time_ = std::max(max_time_, c.time);
}

void ConstraintSet::add_blocked_from(Cell cell, int from_time) {
  auto [it, inserted] = blocked_from_.try_emplace(cell, from_time);
  if (!inserted) it->second = std::min(it->second, from_time);
  max_time_ = std::max(max_time_, from_time);
}

bool ConstraintSet::blocks_vertex(Cell cell, int time) const {
  if (vertex_.count(vertex_key(cell, time)) != 0) return true;
  if (blocked_from_.empty()) return false;  // CBS never uses these: skip the lookup
  const auto it = blocked_from_.find(cell);
  return it != blocked_from_.end() && time >= it->second;
}

bool ConstraintSet::blocks_edge(Cell from, Cell to, int time) const {
  return edge_.count(edge_key(from, to, time)) != 0;
}

int ConstraintSet::last_vertex_time(Cell cell) const {
  if (blocked_from_.count(cell) != 0) return kNever;
  const auto it = last_vertex_time_.find(cell);
  return it == last_vertex_time_.end() ? -1 : it->second;
}

}  // namespace cfp
