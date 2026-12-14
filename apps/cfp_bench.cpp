// cfp_bench: success rate and planning time vs. number of robots, for CBS
// and the prioritized-planning baseline, on random tasks over one site map.
// Design notes and results: docs/05-benchmarks.md
//
//   cfp_bench <site file> [--robots 2,4,8] [--instances 25] [--time-limit 5]
//             [--seed 1] [--csv results/bench.csv]
//
// The site file's own robots are ignored; only its map is used. Every robot
// count gets its own random generator (seed + count), so runs for different
// counts can go in parallel and still give the same instances.
#include <algorithm>
#include <cstdio>
#include <exception>
#include <fstream>
#include <iostream>
#include <queue>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "cfp/cbs.hpp"
#include "cfp/prioritized.hpp"
#include "cfp/site.hpp"
#include "cfp/space_time_astar.hpp"

namespace {

// Free cells in the largest connected area. Tasks are drawn from it so that
// every robot can reach its goal on the static map: failures then come from
// robots getting in each other's way, which is what we want to measure.
std::vector<cfp::Cell> largest_component(const cfp::Grid& g) {
  std::vector<int> label(g.cell_count(), -1);
  std::vector<cfp::Cell> best;
  int next = 0;
  for (std::size_t i = 0; i < g.cell_count(); ++i) {
    const cfp::Cell c = g.cell_at(i);
    if (!g.is_free(c) || label[i] >= 0) continue;
    std::vector<cfp::Cell> comp{c};
    label[i] = next;
    for (std::size_t k = 0; k < comp.size(); ++k) {
      for (const cfp::Cell n : g.neighbors(comp[k])) {
        if (label[g.index(n)] < 0) {
          label[g.index(n)] = next;
          comp.push_back(n);
        }
      }
    }
    if (comp.size() > best.size()) best = comp;
    ++next;
  }
  return best;
}

std::vector<int> parse_list(const std::string& s) {
  std::vector<int> out;
  std::stringstream ss(s);
  std::string item;
  while (std::getline(ss, item, ',')) out.push_back(std::stoi(item));
  return out;
}

double median(std::vector<double> v) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  const std::size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "usage: cfp_bench <site file> [--robots 2,4,8] [--instances 25] [--time-limit 5] "
                 "[--seed 1] [--csv FILE]\n";
    return 2;
  }
  std::vector<int> counts{2, 4, 6, 8, 10, 12, 14, 16, 18, 20};
  int instances = 25;
  double time_limit = 5.0;
  unsigned seed = 1;
  std::string csv_file;
  try {
    for (int i = 2; i + 1 < argc; i += 2) {
      const std::string flag = argv[i], value = argv[i + 1];
      if (flag == "--robots") counts = parse_list(value);
      else if (flag == "--instances") instances = std::stoi(value);
      else if (flag == "--time-limit") time_limit = std::stod(value);
      else if (flag == "--seed") seed = static_cast<unsigned>(std::stoul(value));
      else if (flag == "--csv") csv_file = value;
      else throw std::invalid_argument("unknown option " + flag);
    }

    const cfp::Site site = cfp::load_site_file(argv[1]);
    const cfp::Grid& grid = site.grid;
    const std::vector<cfp::Cell> area = largest_component(grid);

    std::ofstream csv;
    if (!csv_file.empty()) {
      csv.open(csv_file);
      if (!csv) throw std::runtime_error("can't write " + csv_file);
      csv << "map,robots,instance,algorithm,solved,runtime_ms,sum_of_costs,lower_bound,ct_nodes\n";
    }

    std::cout << "site " << site.name << ", " << area.size() << " reachable cells, " << instances
              << " random task sets per robot count, CBS time limit " << time_limit << " s\n\n";
    std::cout << "robots | CBS solved  median ms | prioritized solved  median ms | extra steps (prio vs CBS)\n";

    for (const int k : counts) {
      if (static_cast<std::size_t>(k) > area.size()) break;
      std::mt19937 rng(seed + static_cast<unsigned>(k));
      int cbs_ok = 0, pp_ok = 0, both = 0;
      long extra = 0;
      std::vector<double> cbs_ms, pp_ms;
      for (int inst = 0; inst < instances; ++inst) {
        // Distinct starts, distinct goals (a start may be another robot's goal).
        std::vector<cfp::Cell> starts = area, goals = area;
        std::shuffle(starts.begin(), starts.end(), rng);
        std::shuffle(goals.begin(), goals.end(), rng);
        std::vector<cfp::RobotTask> robots;
        int lower_bound = 0;
        for (int i = 0; i < k; ++i) {
          robots.push_back({"r" + std::to_string(i + 1), starts[i], goals[i]});
          lower_bound += cfp::distance_map(grid, goals[i])[grid.index(starts[i])];
        }

        cfp::CbsOptions opt;
        opt.time_limit_s = time_limit;
        opt.max_expansions = 200000;  // memory guard; the time limit usually stops it first
        const auto c = cfp::cbs(grid, robots, opt);
        const auto p = cfp::prioritized_planning(grid, robots);

        cbs_ms.push_back(c.runtime_s * 1000.0);  // failures count at the limit: a fair median
        pp_ms.push_back(p.runtime_s * 1000.0);
        cbs_ok += c.solved;
        pp_ok += p.solved;
        if (c.solved && p.solved) {
          ++both;
          extra += p.sum_of_costs - c.sum_of_costs;
        }
        if (csv) {
          csv << site.name << "," << k << "," << inst << ",cbs," << c.solved << "," << c.runtime_s * 1000.0 << ","
              << (c.solved ? c.sum_of_costs : -1) << "," << lower_bound << "," << c.high_level_expanded << "\n";
          csv << site.name << "," << k << "," << inst << ",prioritized," << p.solved << "," << p.runtime_s * 1000.0
              << "," << (p.solved ? p.sum_of_costs : -1) << "," << lower_bound << ",0\n";
        }
      }
      char gap[64] = "-";
      if (both) std::snprintf(gap, sizeof gap, "%.1f avg over %d", static_cast<double>(extra) / both, both);
      char line[200];
      std::snprintf(line, sizeof line, "%6d | %4d/%-3d %9.2f | %11d/%-3d %9.2f | %s", k, cbs_ok, instances,
                    median(cbs_ms), pp_ok, instances, median(pp_ms), gap);
      std::cout << line << std::endl;
    }
  } catch (const std::exception& e) {
    std::cerr << "error: " << e.what() << "\n";
    return 1;
  }
  return 0;
}
