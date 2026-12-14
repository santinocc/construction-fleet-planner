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

  bool blocks_vertex(Cell cell, int time) const;
  bool blocks_edge(Cell from, Cell to, int time) const;

  // Latest time at which `cell` has a vertex constraint, or -1 if none.
  // The search uses it for the goal: a robot may only finish once it can
  // stay at its goal forever.
  int last_vertex_time(Cell cell) const;

  // Latest time of any constraint, or -1 if the set is empty.
  int max_time() const { return max_time_; }
  bool empty() const { return vertex_.empty() && edge_.empty(); }
  std::size_t size() const { return vertex_.size() + edge_.size(); }

 private:
  // Keys pack coordinates and time into 64 bits so lookups are one hash.
  static std::uint64_t vertex_key(Cell c, int t);
  static std::uint64_t edge_key(Cell from, Cell to, int t);

  std::unordered_set<std::uint64_t> vertex_;
  std::unordered_set<std::uint64_t> edge_;
  std::unordered_map<Cell, int, CellHash> last_vertex_time_;
  int max_time_ = -1;
};

}  // namespace cfp
