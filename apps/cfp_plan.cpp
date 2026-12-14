// cfp_plan: load a site, plan each robot alone with A*, show where those
// independent paths collide, then solve the whole fleet with CBS.
// With --json FILE it also writes the map and both plans for
// tools/animate.py, which draws the side-by-side animation.
#include <exception>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "cfp/astar.hpp"
#include "cfp/cbs.hpp"
#include "cfp/conflicts.hpp"
#include "cfp/site.hpp"

namespace {

std::string str(cfp::Cell c) { return "(" + std::to_string(c.x) + "," + std::to_string(c.y) + ")"; }

void write_paths(std::ostream& out, const std::vector<cfp::Path>& paths) {
  out << "[";
  for (std::size_t i = 0; i < paths.size(); ++i) {
    out << (i ? ",\n    [" : "\n    [");
    for (std::size_t t = 0; t < paths[i].size(); ++t) {
      out << (t ? "," : "") << "[" << paths[i][t].x << "," << paths[i][t].y << "]";
    }
    out << "]";
  }
  out << "]";
}

// Small hand-written JSON: ids come from the site file, which only allows
// plain tokens, so no escaping is needed.
void write_json(const std::string& file, const cfp::Site& site, const std::vector<cfp::Path>& independent,
                const std::vector<cfp::Path>& cbs_paths) {
  std::ofstream out(file);
  if (!out) throw std::runtime_error("can't write " + file);
  out << "{\n  \"name\": \"" << site.name << "\",\n  \"width\": " << site.grid.width()
      << ",\n  \"height\": " << site.grid.height() << ",\n  \"obstacles\": [";
  bool first = true;
  for (int y = 0; y < site.grid.height(); ++y)
    for (int x = 0; x < site.grid.width(); ++x)
      if (!site.grid.is_free({x, y})) {
        out << (first ? "" : ",") << "[" << x << "," << y << "]";
        first = false;
      }
  out << "],\n  \"robots\": [";
  for (std::size_t i = 0; i < site.robots.size(); ++i) {
    out << (i ? ", " : "") << "\"" << site.robots[i].id << "\"";
  }
  out << "],\n  \"independent\": ";
  write_paths(out, independent);
  out << ",\n  \"cbs\": ";
  write_paths(out, cbs_paths);
  out << "\n}\n";
}

}  // namespace

int main(int argc, char** argv) {
  std::string json_file;
  if (argc == 4 && std::string(argv[2]) == "--json") json_file = argv[3];
  if (argc != 2 && json_file.empty()) {
    std::cerr << "usage: cfp_plan <site file> [--json FILE]\n";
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
    if (!json_file.empty()) {
      write_json(json_file, site, independent, r.paths);
      std::cout << "\nwrote " << json_file << "\n";
    }
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
