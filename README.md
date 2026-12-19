# construction-fleet-planner

Collision-free path planning for a fleet of robots on a construction site, written in
C++17 with ROS 2 nodes. Robots that each take their own shortest path crash into each
other at doorways and between material stacks; this project plans the whole fleet
together with **Conflict-Based Search (CBS)** so that no two robots are ever in the same
cell, or swap cells, at the same time.

This is a learning project, built with Claude Duet: Claude wrote most of the code, and I directed
the work, reviewed it and made the decisions. I am now going through it step by step to
learn how each part works.

**Status:** Part 1 is finished: the C++ planners (A\*, space-time A\*, CBS, prioritized
planning), the benchmarks and the ROS 2 nodes. Part 2, not started: task allocation (greedy
vs. auction/Hungarian), a multi-threaded fleet manager, behavior trees and a Docker build.

![Left: each robot plans alone and they collide. Right: CBS plans the fleet with no collisions](docs/img/demo.gif)

## What it does

- **Site model:** a 2D grid read from a text file, with material stacks, crane bases,
  a walled building with one-cell doors, and each robot's start and goal.
- **A\*** for one robot, then **space-time A\*** that respects "not this cell at that
  time" constraints.
- **CBS**, an optimal multi-robot planner: it finds the earliest collision, splits into
  two branches (one robot or the other must avoid it) and searches the cheapest branch first.
- **Prioritized planning** as a fast baseline: robots plan one by one and the earlier
  ones become moving obstacles. Faster, but not optimal and can fail where CBS succeeds.
- **Benchmarks** on a 32x32 construction site from 4 to 40 robots, with a fixed time limit.
- **ROS 2 Jazzy nodes:** a planner node publishes the site map and the fleet plan, a
  fleet simulator plays the plan back, and RViz shows the robots moving.
- **54 unit tests** (GoogleTest), run in GitHub Actions on every push, also under
  AddressSanitizer and UBSan.

## Results

![Success rate, planning time and extra cost of prioritized planning](docs/img/benchmark.png)

25 random start and goal sets per robot count on the 32x32 site, 5 s limit per run:

| Robots | CBS solved | CBS median time | Prioritized: extra steps vs CBS |
|---|---|---|---|
| 8  | 25 / 25 | 0.4 ms  | 2.4 |
| 16 | 24 / 25 | 1.9 ms  | 7.4 |
| 24 | 16 / 25 | 42 ms   | 19.1 |
| 32 | 8 / 25  | over limit | 49.1 |

CBS is exact and fast up to about 20 robots, then the number of conflicts grows
quickly and it hits the time limit. Prioritized planning solved every set, with a median
under 5 ms even at 40 robots, but its plans cost about 2 to 8 percent more, and it fails
on cases like a robot parking in a corridor that another robot needs. Full numbers are in `results/` and `docs/05-benchmarks.md`.

## ROS 2

![RViz showing the site map, six robots and their planned paths](docs/img/rviz.png)

| Name | Type | What it carries |
|---|---|---|
| `/site_map` | `nav_msgs/OccupancyGrid` (latched) | the site, for RViz's Map display |
| `/fleet_plan` | `cfp_interfaces/FleetPlan` (latched) | every robot's cell at every time step |
| `/fleet_markers` | `visualization_msgs/MarkerArray` | robots, labels, goals and paths |
| TF `map` to `robot_<id>` | transforms | each robot's current position |
| `/planner/replan` | `std_srvs/Trigger` service | plan again with the current parameters |

Parameters on `/planner`: `site_file`, `algorithm` (`cbs` or `prioritized`),
`resolution`, `time_limit_s`. Switch planners while it runs:

```
ros2 param set /planner algorithm prioritized
ros2 service call /planner/replan std_srvs/srv/Trigger
```

## Build and run

C++ library, tests and command-line tools (CMake 3.16+, a C++17 compiler; GoogleTest is
used from the system or downloaded):

```
cmake -S . -B build && cmake --build build -j
ctest --test-dir build --output-on-failure
./build/cfp_plan maps/site_doorway.txt
./build/cfp_bench maps/construction_site_32.txt --robots 4,8,12,16,20 --instances 10
```

The animation and chart scripts in `tools/` need Python 3 with Pillow and matplotlib.

ROS 2 Jazzy on a Mac, using Docker and a desktop in the browser:

```
docker run -d --name cfp-ros -p 6080:80 --shm-size=512m \
  -v "$PWD":/home/ubuntu/construction-fleet-planner tiryoh/ros2-desktop-vnc:jazzy
```

Open http://localhost:6080, start a terminal on that desktop, then:

```
cd ~/construction-fleet-planner
source /opt/ros/jazzy/setup.bash
bash ros2/build.sh
source install_ros/setup.bash
ros2 launch cfp_ros demo.launch.py          # site:=construction_site_32.txt algorithm:=prioritized
```

On Ubuntu 24.04 with ROS 2 Jazzy installed, run the same last five commands directly.

## Design notes

Each step has a short note with the reasoning behind its choices, in `docs/`:
`01-skeleton.md`, `02-astar.md`, `03-space-time-astar.md`, `04-cbs.md`,
`05-benchmarks.md`, `06-ros2.md`.

## Limits

- Grid world with unit moves and equal speeds; no robot size, turning or acceleration.
- Plans are computed once for a set of tasks; there is no lifelong task assignment.
- The fleet simulator replays the plan exactly. A real deployment would hand each robot
  its waypoints through its own navigation stack (for example Nav2) and a fleet manager
  such as Open-RMF, and replan when a robot falls behind.

## License

Apache License 2.0, see `LICENSE`.
