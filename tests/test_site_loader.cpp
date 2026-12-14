#include <gtest/gtest.h>

#include <sstream>
#include <string>

#include "cfp/site.hpp"

using cfp::Cell;
using cfp::SiteParseError;

namespace {

cfp::Site parse(const std::string& text) {
  std::istringstream in(text);
  return cfp::load_site(in);
}

const char* kValid =
    "# test site\n"
    "name tiny\n"
    "size 4 3   # width height\n"
    "map\n"
    "....\n"
    ".@T.\n"
    "....\n"
    "robot a 0 0 3 2\n"
    "robot b 3 0 0 2\n";

}  // namespace

TEST(SiteLoader, ParsesValidSite) {
  const auto site = parse(kValid);
  EXPECT_EQ(site.name, "tiny");
  EXPECT_EQ(site.grid.width(), 4);
  EXPECT_EQ(site.grid.height(), 3);
  EXPECT_FALSE(site.grid.is_free({1, 1}));  // '@'
  EXPECT_FALSE(site.grid.is_free({2, 1}));  // 'T'
  EXPECT_EQ(site.grid.free_cell_count(), 10u);
  ASSERT_EQ(site.robots.size(), 2u);
  EXPECT_EQ(site.robots[0].id, "a");
  EXPECT_EQ(site.robots[0].start, (Cell{0, 0}));
  EXPECT_EQ(site.robots[0].goal, (Cell{3, 2}));
}

TEST(SiteLoader, ErrorMessageHasLineNumber) {
  try {
    parse("size 2 2\nmap\n..\n.x\nrobot a 0 0 1 0\n");
    FAIL() << "expected SiteParseError";
  } catch (const SiteParseError& e) {
    EXPECT_NE(std::string(e.what()).find("line 4"), std::string::npos) << e.what();
  }
}

TEST(SiteLoader, RejectsMalformedFiles) {
  EXPECT_THROW(parse("size 2 2\nrobot a 0 0 1 1\n"), SiteParseError);               // no map
  EXPECT_THROW(parse("map\n..\n"), SiteParseError);                                  // map before size
  EXPECT_THROW(parse("size 2 2\nmap\n..\n"), SiteParseError);                        // too few rows
  EXPECT_THROW(parse("size 2 2\nmap\n...\n..\nrobot a 0 0 1 1\n"), SiteParseError);  // row too long
  EXPECT_THROW(parse("size 2 2\nmap\n..\n..\n"), SiteParseError);                    // no robots
  EXPECT_THROW(parse("size 2 2\nmap\n..\n..\nrobt a 0 0 1 1\n"), SiteParseError);    // typo
  EXPECT_THROW(parse("size 0 2\n"), SiteParseError);                                 // bad size
  EXPECT_THROW(parse("size 2 2\nmap\n..\n..\nrobot a 0 0 1\n"), SiteParseError);     // missing coord
}

TEST(SiteLoader, RejectsBadRobots) {
  const std::string head = "size 3 2\nmap\n.@.\n...\n";
  EXPECT_THROW(parse(head + "robot a 1 0 2 1\n"), SiteParseError);                    // start on obstacle
  EXPECT_THROW(parse(head + "robot a 0 0 5 1\n"), SiteParseError);                    // goal off grid
  EXPECT_THROW(parse(head + "robot a 0 0 2 1\nrobot a 2 0 0 1\n"), SiteParseError);   // duplicate id
  EXPECT_THROW(parse(head + "robot a 0 0 2 1\nrobot b 0 0 0 1\n"), SiteParseError);   // shared start
  EXPECT_THROW(parse(head + "robot a 0 0 2 1\nrobot b 2 0 2 1\n"), SiteParseError);   // shared goal
}

TEST(SiteLoader, LoadsShippedSampleSites) {
  const std::string dir = CFP_MAPS_DIR;
  const auto three = cfp::load_site_file(dir + "/site_3robots.txt");
  EXPECT_EQ(three.robots.size(), 3u);
  const auto five = cfp::load_site_file(dir + "/site_5robots.txt");
  EXPECT_EQ(five.robots.size(), 5u);
  EXPECT_THROW(cfp::load_site_file(dir + "/does_not_exist.txt"), SiteParseError);
}
