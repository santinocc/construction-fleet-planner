# Step 1: Project skeleton and site format

## What's here
- `cfp_core`: a plain C++17 library (grid, site loader, planners). No ROS inside.
- `cfp_plan`: a small command-line tool that loads a site and plans each robot.
- `cfp_tests_core` and `cfp_tests_astar`: GoogleTest suites, run with `ctest`.
- `maps/`: two sample sites with 3 and 5 robots.

## Design choices and trade-offs

**Planner core separate from ROS.** The algorithms live in a library with no ROS
dependency. ROS 2 nodes (step 7) become thin wrappers that convert messages and call
the library. That keeps unit tests fast, lets benchmarks run without ROS, and means the
planner can be reused in another framework. Cost: one extra layer of message conversion.

**C++17.** It is the default standard for ROS 2 Humble and Jazzy, so the same library
links into ROS nodes without flags. C++20 would add concepts and ranges, which this
project doesn't need yet.

**CMake with `find_package(GTest)` and a FetchContent fallback.** A system GoogleTest is
used if installed (apt `libgtest-dev`, brew `googletest`); otherwise CMake downloads
a pinned version. Tests are registered with `gtest_discover_tests`, so `ctest` lists
each test case on its own line.

**4-connected grid, unit cost.** Robots move up, down, left or right, one cell per time
step. This matches the standard multi-agent path finding (MAPF) benchmark setting, so
CBS results can be compared with published ones. Diagonal moves would make paths
shorter but complicate collision rules (two robots crossing diagonally).

**Grid stored as a flat `std::vector<uint8_t>`, row-major.** One contiguous block is
cache friendly, and `index(cell)` lets search code use flat arrays for g-scores and
parents instead of hash maps. `std::vector<bool>` was avoided: it is a bit-packed proxy
container, slower to access and you can't take a normal reference to an element.

**Fixed neighbour order (up, right, down, left).** Makes search results identical on
every run and machine, which matters for reproducible tests and benchmarks.

**`neighbors()` returns a `std::vector`.** Simple and readable, but it allocates on every
call. If benchmarks show it matters, it can return a fixed `std::array` plus a count.
Measure first, then optimize.

**Text site format with MovingAI-style map characters.** `.` is free, `@` and `T` are
obstacles, the same characters as the MovingAI MAPF benchmark maps, so those maps can
be pasted in. The loader is strict: it rejects unknown keywords, wrong row lengths,
robots on obstacles, duplicate ids, and shared starts or goals, and every error names
the line. Bad input fails loudly at load time instead of causing odd planner behaviour.

**Errors: exceptions for broken input, a result flag for "no path".** A malformed file
or an invalid start is a caller mistake, so it throws. An unreachable goal is a normal
outcome on a site, so `astar` returns `found == false`.

## Site file format
```
# comments start with '#' (outside the map block)
name site_3robots
size 12 8            # width height
map
............         # exactly `height` rows of `width` characters
..@@..TT....
...
robot r1 0 0 11 7    # id start_x start_y goal_x goal_y
```
Coordinates: x is the column (0 = left), y is the row (0 = top).

## Build and test
```
cmake -S . -B build
cmake --build build -j
ctest --test-dir build --output-on-failure
./build/cfp_plan maps/site_3robots.txt
```
