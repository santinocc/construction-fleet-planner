#include <fstream>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "cfp/site.hpp"

namespace cfp {
namespace {

constexpr int kMaxSide = 10000;  // guard against absurd sizes in a bad file

[[noreturn]] void fail(int line_no, const std::string& msg) {
  throw SiteParseError("site file line " + std::to_string(line_no) + ": " + msg);
}

std::string trim(const std::string& s) {
  const auto first = s.find_first_not_of(" \t\r");
  if (first == std::string::npos) return "";
  const auto last = s.find_last_not_of(" \t\r");
  return s.substr(first, last - first + 1);
}

// Strips a trailing "# comment" from a keyword line.
std::string strip_comment(const std::string& s) {
  const auto hash = s.find('#');
  return trim(hash == std::string::npos ? s : s.substr(0, hash));
}

bool is_obstacle_char(char ch) { return ch == '@' || ch == 'T'; }

}  // namespace

Site load_site(std::istream& in) {
  std::string name = "unnamed_site";
  int width = 0;
  int height = 0;
  std::vector<std::string> rows;
  bool have_map = false;
  struct RawRobot {
    RobotTask task;
    int line_no;
  };
  std::vector<RawRobot> raw_robots;

  std::string line;
  int line_no = 0;
  while (std::getline(in, line)) {
    ++line_no;
    const std::string content = strip_comment(line);
    if (content.empty()) continue;

    std::istringstream ss(content);
    std::string keyword;
    ss >> keyword;

    if (keyword == "name") {
      if (!(ss >> name)) fail(line_no, "expected: name <identifier>");
    } else if (keyword == "size") {
      if (!(ss >> width >> height)) fail(line_no, "expected: size <width> <height>");
      if (width <= 0 || height <= 0 || width > kMaxSide || height > kMaxSide) {
        fail(line_no, "size out of range (1.." + std::to_string(kMaxSide) + ")");
      }
    } else if (keyword == "map") {
      if (width == 0) fail(line_no, "'size' must come before 'map'");
      if (have_map) fail(line_no, "duplicate 'map' block");
      // The next `height` lines are map rows, read raw ('#' is not special here).
      for (int r = 0; r < height; ++r) {
        if (!std::getline(in, line)) fail(line_no, "map ended early, expected " + std::to_string(height) + " rows");
        ++line_no;
        std::string row = trim(line);
        if (static_cast<int>(row.size()) != width) {
          fail(line_no, "map row has " + std::to_string(row.size()) + " cells, expected " + std::to_string(width));
        }
        for (char ch : row) {
          if (ch != '.' && !is_obstacle_char(ch)) {
            fail(line_no, std::string("unknown map character '") + ch + "' (use '.', '@' or 'T')");
          }
        }
        rows.push_back(std::move(row));
      }
      have_map = true;
    } else if (keyword == "robot") {
      RobotTask t;
      if (!(ss >> t.id >> t.start.x >> t.start.y >> t.goal.x >> t.goal.y)) {
        fail(line_no, "expected: robot <id> <start_x> <start_y> <goal_x> <goal_y>");
      }
      raw_robots.push_back({t, line_no});
    } else {
      fail(line_no, "unknown keyword '" + keyword + "'");
    }

    std::string extra;
    if (keyword != "map" && (ss >> extra)) fail(line_no, "unexpected extra text '" + extra + "'");
  }

  if (!have_map) fail(line_no, "missing 'map' block");
  if (raw_robots.empty()) fail(line_no, "no robots defined");

  Grid grid(width, height);
  for (int y = 0; y < height; ++y) {
    for (int x = 0; x < width; ++x) {
      if (is_obstacle_char(rows[static_cast<std::size_t>(y)][static_cast<std::size_t>(x)])) {
        grid.set_blocked({x, y});
      }
    }
  }

  std::set<std::string> ids;
  std::set<Cell> starts;
  std::set<Cell> goals;
  std::vector<RobotTask> robots;
  for (const auto& rr : raw_robots) {
    const RobotTask& t = rr.task;
    if (!ids.insert(t.id).second) fail(rr.line_no, "duplicate robot id '" + t.id + "'");
    if (!grid.is_free(t.start)) fail(rr.line_no, "robot '" + t.id + "' start is outside the grid or on an obstacle");
    if (!grid.is_free(t.goal)) fail(rr.line_no, "robot '" + t.id + "' goal is outside the grid or on an obstacle");
    // Two robots can't share a start (they'd collide at t=0) or a goal
    // (they'd collide once both arrive and wait there).
    if (!starts.insert(t.start).second) fail(rr.line_no, "robot '" + t.id + "' shares a start cell");
    if (!goals.insert(t.goal).second) fail(rr.line_no, "robot '" + t.id + "' shares a goal cell");
    robots.push_back(t);
  }

  return Site{name, std::move(grid), std::move(robots)};
}

Site load_site_file(const std::string& path) {
  std::ifstream in(path);
  if (!in) throw SiteParseError("cannot open site file: " + path);
  return load_site(in);
}

}  // namespace cfp
