// Conflict-Based Search. Design notes: docs/04-cbs.md
#include "cfp/cbs.hpp"

#include <algorithm>
#include <chrono>
#include <optional>
#include <stdexcept>
#include <utility>

#include "cfp/conflicts.hpp"
#include "cfp/constraints.hpp"
#include "cfp/space_time_astar.hpp"

namespace cfp {
namespace {

// One rule for one robot, as stored in the constraint tree.
struct AgentConstraint {
  std::size_t agent;
  bool is_edge;
  Cell cell;   // vertex: the cell; edge: the cell moved from
  Cell to;     // edge only: the cell moved to
  int time;
};

// A node of the constraint tree: a set of rules and the best plan that
// respects them. Its cost is a lower bound for every node below it.
struct CtNode {
  std::vector<AgentConstraint> constraints;  // all rules from the root down
  std::vector<Path> paths;
  int cost = 0;
  std::size_t conflicts = 0;
};

// Best-first order for the constraint tree, as a "less" for a max-heap:
// lower cost first; on equal cost, fewer conflicts first.
bool worse(const CtNode& a, const CtNode& b) {
  if (a.cost != b.cost) return a.cost > b.cost;
  return a.conflicts > b.conflicts;
}

ConstraintSet constraints_for(const std::vector<AgentConstraint>& all, std::size_t agent) {
  ConstraintSet cs;
  for (const auto& c : all) {
    if (c.agent != agent) continue;
    if (c.is_edge) {
      cs.add(EdgeConstraint{c.cell, c.to, c.time});
    } else {
      cs.add(VertexConstraint{c.cell, c.time});
    }
  }
  return cs;
}

}  // namespace

CbsResult cbs(const Grid& grid, const std::vector<RobotTask>& robots, CbsOptions options) {
  using Clock = std::chrono::steady_clock;
  const auto started = Clock::now();
  const auto elapsed = [&started] { return std::chrono::duration<double>(Clock::now() - started).count(); };

  CbsResult result;
  const std::size_t n = robots.size();

  // One exact-distance heuristic per robot, reused by every replan.
  std::vector<std::vector<int>> heuristics;
  heuristics.reserve(n);
  for (const auto& r : robots) {
    if (!grid.is_free(r.start) || !grid.is_free(r.goal)) {
      throw std::invalid_argument("cbs: robot '" + r.id + "' start or goal is not a free cell");
    }
    heuristics.push_back(distance_map(grid, r.goal));
  }

  const auto plan = [&](std::size_t agent, const std::vector<AgentConstraint>& constraints) {
    SpaceTimeOptions st;
    st.heuristic = &heuristics[agent];
    const auto r = space_time_astar(grid, robots[agent].start, robots[agent].goal,
                                    constraints_for(constraints, agent), st);
    result.low_level_expanded += r.expanded;
    return r;
  };

  // Root: every robot's own shortest path, ignoring the others.
  CtNode root;
  for (std::size_t i = 0; i < n; ++i) {
    auto r = plan(i, root.constraints);
    if (!r.found) {  // a robot can't reach its goal even alone
      result.runtime_s = elapsed();
      return result;
    }
    root.paths.push_back(std::move(r.path));
  }
  root.cost = sum_of_costs(root.paths);
  root.conflicts = count_conflicts(root.paths);

  // Open list as a heap in a plain vector, so the best node can be MOVED out
  // (std::priority_queue only gives const access to its top).
  std::vector<CtNode> open;
  open.push_back(std::move(root));
  result.high_level_generated = 1;

  while (!open.empty()) {
    if (result.high_level_expanded >= options.max_expansions ||
        (options.time_limit_s > 0 && elapsed() > options.time_limit_s)) {
      result.hit_limit = true;
      break;
    }

    std::pop_heap(open.begin(), open.end(), worse);
    CtNode node = std::move(open.back());
    open.pop_back();
    ++result.high_level_expanded;

    const auto conflict = find_first_conflict(node.paths);
    if (!conflict) {  // lowest-cost node with no collisions: optimal
      result.solved = true;
      result.paths = std::move(node.paths);
      result.sum_of_costs = node.cost;
      break;
    }

    // Split on the conflict: in one child robot a must avoid it, in the other
    // robot b must. Any valid plan satisfies at least one of the two, so no
    // solution is lost, and each child replans only the robot that changed.
    for (const std::size_t agent : {conflict->a, conflict->b}) {
      AgentConstraint rule{};
      rule.agent = agent;
      rule.time = conflict->time;
      if (conflict->type == Conflict::Type::Vertex) {
        rule.is_edge = false;
        rule.cell = conflict->cell;
      } else {
        rule.is_edge = true;
        // Conflict cell/other_cell are robot a's move; robot b moved the other way.
        rule.cell = agent == conflict->a ? conflict->cell : conflict->other_cell;
        rule.to = agent == conflict->a ? conflict->other_cell : conflict->cell;
      }

      CtNode child;
      child.constraints = node.constraints;
      child.constraints.push_back(rule);
      auto r = plan(agent, child.constraints);
      if (!r.found) continue;  // this branch has no valid plan: prune it
      child.paths = node.paths;
      child.paths[agent] = std::move(r.path);
      child.cost = sum_of_costs(child.paths);
      child.conflicts = count_conflicts(child.paths);

      open.push_back(std::move(child));
      std::push_heap(open.begin(), open.end(), worse);
      ++result.high_level_generated;
    }
  }

  result.runtime_s = elapsed();
  return result;
}

}  // namespace cfp
