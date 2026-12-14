# construction-fleet-planner

Multi-robot path planning for a construction site, in C++17: a 2D site grid with
3 to 5 robots, single-robot A*, then Conflict-Based Search (CBS) for collision-free
plans, benchmarks, a simple visualization and ROS 2 nodes.

![Robots planning alone collide; CBS plans the fleet with no collisions](docs/img/demo.gif)

Status: steps 1-5 done: site format, A*, space-time A*, Conflict-Based Search,
a prioritized-planning baseline, benchmarks and the animation. ROS 2 nodes are next.

```
cmake -S . -B build && cmake --build build -j
ctest --test-dir build --output-on-failure
./build/cfp_plan maps/site_doorway.txt
./build/cfp_bench maps/construction_site_32.txt --robots 4,8,12,16,20 --instances 10
```

The animation and chart scripts in `tools/` need Python 3 with Pillow and matplotlib.

Design notes for each step, with the reasoning behind every choice, are in `docs/`:
`01-skeleton.md`, `02-astar.md`, `03-space-time-astar.md`, `04-cbs.md`, `05-benchmarks.md`.
