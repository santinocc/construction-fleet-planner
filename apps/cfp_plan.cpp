// cfp_plan: load a site, plan each robot alone with A*, show where those
// independent paths collide, then solve the whole fleet with CBS.
#include <exception>
#include <iostream>
#include <string>
#include <vector>

#include "cfp/astar.hpp"
#include "cfp/cbs.hpp"
#include "cfp/conflicts.hpp"
#include "cfp/site.hpp"

namespace {

std::string str(cfp::Cell c) { return "(" + std::to_string(c.x) + "," + std::to_string(c.y) + ")"; }

}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: cfp_plan <site file>\n";
    return 2;
  }
  try {
    const cfp::Site site = cfp::load_site_file(argv[1]);
    std::cout << "site " << site.name << ": " << site.grid.width() << "x" << site.grid.height() << ", "
              << site.grid.free_cell_count() << " free cells, " << site.robots.size() << " robots\n\n";

    std::cout << "1) Each robot alone (A*, ignoring the others)\n";
    std::vector<cfp::Path> independent;
    for (const auto& robot : site.robots) {
      const auto r = cfp::astar(site.grid, robot.start, robot.goal);
      std::cout << "   " << robot.id << " " << str(robot.start) << " -> " << str(robot.goal) << ": ";
      if (!r.found) {
        std::cout << "no path\n";
        return 1;
      }
      std::cout << r.path.size() - 1 << " moves\n";
      independent.push_back(r.path);
    }
    const auto first = cfp::find_first_conflict(independent);
    std::cout << "   total " << cfp::sum_of_costs(independent) << " steps, "
              << cfp::count_conflicts(independent) << " collisions";
    if (first) {
      std::cout << " (first: " << site.robots[first->a].id << " and " << site.robots[first->b].id << " "
                << (first->type == cfp::Conflict::Type::Vertex ? "meet at " : "swap through ")
                << str(first->cell) << " at t=" << first->time << ")";
    }
    std::cout << "\n\n2) Whole fleet with Conflict-Based Search\n";
    const auto r = cfp::cbs(site.grid, site.robots);
    if (!r.solved) {
      std::cout << "   no plan found" << (r.hit_limit ? " within the search budget" : "") << "\n";
      return 1;
    }
    for (std::size_t i = 0; i < r.paths.size(); ++i) {
      std::cout << "   " << site.robots[i].id << ": arrives at t=" << r.paths[i].size() - 1 << "\n";
    }
    std::cout << "   total " << r.sum_of_costs << " steps, 0 collisions, " << r.high_level_expanded
              << " constraint-tree nodes, " << r.runtime_s * 1000.0 << " ms\n";
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
