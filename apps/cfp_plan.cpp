// cfp_plan: load a site file and plan each robot on its own with A*.
// Robots ignore each other here; collisions are handled by CBS in step 4.
#include <exception>
#include <iostream>
#include <string>

#include "cfp/astar.hpp"
#include "cfp/site.hpp"

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: cfp_plan <site file>\n";
    return 2;
  }
  try {
    const cfp::Site site = cfp::load_site_file(argv[1]);
    std::cout << "site " << site.name << ": " << site.grid.width() << "x" << site.grid.height() << ", "
              << site.grid.free_cell_count() << " free cells, " << site.robots.size() << " robots\n";
    for (const auto& robot : site.robots) {
      const auto r = cfp::astar(site.grid, robot.start, robot.goal);
      std::cout << "  " << robot.id << " (" << robot.start.x << "," << robot.start.y << ") -> (" << robot.goal.x
                << "," << robot.goal.y << "): ";
      if (r.found) {
        std::cout << r.path.size() - 1 << " moves, " << r.expanded << " nodes expanded\n";
      } else {
        std::cout << "no path (" << r.expanded << " nodes expanded)\n";
      }
    }
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
