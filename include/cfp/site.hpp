#pragma once

#include <istream>
#include <stdexcept>
#include <string>
#include <vector>

#include "cfp/grid.hpp"

namespace cfp {

// One robot's job: drive from start to goal.
struct RobotTask {
  std::string id;
  Cell start;
  Cell goal;
};

// A construction site: the grid plus the robots that must cross it.
struct Site {
  std::string name;
  Grid grid;
  std::vector<RobotTask> robots;
};

// Thrown when a site file is malformed. what() includes the line number.
class SiteParseError : public std::runtime_error {
 public:
  using std::runtime_error::runtime_error;
};

// Parses a site from text. Format (see docs/01-skeleton.md):
//
//   # comment lines start with '#' (outside the map block)
//   name small_site
//   size 10 6            # width height
//   map
//   ..........           # exactly `height` rows of `width` chars
//   ..@@......           # '.' free, '@' or 'T' obstacle (MovingAI style)
//   ...
//   robot r1 0 0 9 5     # id start_x start_y goal_x goal_y
//
// Validates bounds, obstacles, unique ids, unique starts and unique goals.
Site load_site(std::istream& in);

// Opens and parses a file. Throws SiteParseError (also if it can't be opened).
Site load_site_file(const std::string& path);

}  // namespace cfp
