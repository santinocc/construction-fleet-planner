#pragma once

#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>

#include "cfp/grid.hpp"

namespace cfp {

// "This robot must not be at `cell` at time `time`."
struct VertexConstraint {
  Cell cell;
  int time = 0;
};

// "This robot must not move from `from` to `to` arriving at time `time`"
// (that is, during the step from time-1 to time).
struct EdgeConstraint {
  Cell from;
  Cell to;
  int time = 0;
};

// The set of constraints one robot must respect. CBS (step 4) builds one of
// these per robot per tree node; the low-level search only reads it.
class ConstraintSet {
 public:
  void add(VertexConstraint c);
  void add(EdgeConstraint c);
  // "`cell` is blocked from `from_time` onward": a robot parked there for
  // good. Used by prioritized planning (step 5), where an earlier robot's
  // goal stays occupied after it arrives. One entry replaces an unbounded
  // number of vertex constraints.
  void add_blocked_from(Cell cell, int from_time);

  bool blocks_vertex(Cell cell, int time) const;
  bool blocks_edge(Cell from, Cell to, int time) const;

  // Latest time at which `cell` has a vertex constraint, or -1 if none.
  // The search uses it for the goal: a robot may only finish once it can
  // stay at its goal forever. A cell blocked for good returns kNever.
  int last_vertex_time(Cell cell) const;
  static constexpr int kNever = 2147483647;

  // Latest time at which any constraint starts, or -1 if the set is empty.
  // After it the map no longer changes, which bounds the search horizon.
  int max_time() const { return max_time_; }
  bool empty() const { return vertex_.empty() && edge_.empty() && blocked_from_.empty(); }
  std::size_t size() const { return vertex_.size() + edge_.size() + blocked_from_.size(); }

 private:
  // Keys pack coordinates and time into 64 bits so lookups are one hash.
  static std::uint64_t vertex_key(Cell c, int t);
  static std::uint64_t edge_key(Cell from, Cell to, int t);

  std::unordered_set<std::uint64_t> vertex_;
  std::unordered_set<std::uint64_t> edge_;
  std::unordered_map<Cell, int, CellHash> last_vertex_time_;
  std::unordered_map<Cell, int, CellHash> blocked_from_;
  int max_time_ = -1;
};

}  // namespace cfp
