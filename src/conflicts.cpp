#include "cfp/conflicts.hpp"

#include <algorithm>

namespace cfp {
namespace {

int horizon(const std::vector<Path>& paths) {
  std::size_t longest = 0;
  for (const auto& p : paths) longest = std::max(longest, p.size());
  return static_cast<int>(longest);
}

// Calls visit(conflict) for every conflict in time order; stops early if
// visit returns false. One scan serves both "first" and "count".
template <typename Visit>
void scan_conflicts(const std::vector<Path>& paths, Visit visit) {
  const int last = horizon(paths);
  for (int t = 0; t < last; ++t) {
    for (std::size_t a = 0; a < paths.size(); ++a) {
      for (std::size_t b = a + 1; b < paths.size(); ++b) {
        const Cell pa = position_at(paths[a], t);
        const Cell pb = position_at(paths[b], t);
        if (pa == pb) {
          if (!visit(Conflict{Conflict::Type::Vertex, a, b, pa, pa, t})) return;
          continue;
        }
        if (t > 0) {
          const Cell prev_a = position_at(paths[a], t - 1);
          const Cell prev_b = position_at(paths[b], t - 1);
          if (prev_a == pb && prev_b == pa) {
            if (!visit(Conflict{Conflict::Type::Edge, a, b, prev_a, pa, t})) return;
          }
        }
      }
    }
  }
}

}  // namespace

Cell position_at(const Path& path, int t) {
  if (t < static_cast<int>(path.size())) return path[static_cast<std::size_t>(t)];
  return path.back();
}

std::optional<Conflict> find_first_conflict(const std::vector<Path>& paths) {
  std::optional<Conflict> first;
  scan_conflicts(paths, [&first](const Conflict& c) {
    first = c;
    return false;
  });
  return first;
}

std::size_t count_conflicts(const std::vector<Path>& paths) {
  std::size_t n = 0;
  scan_conflicts(paths, [&n](const Conflict&) {
    ++n;
    return true;
  });
  return n;
}

int sum_of_costs(const std::vector<Path>& paths) {
  int total = 0;
  for (const auto& p : paths) total += static_cast<int>(p.size()) - 1;
  return total;
}

}  // namespace cfp
