# construction-fleet-planner

Multi-robot path planning for a construction site, in C++17: a 2D site grid with
3 to 5 robots, single-robot A*, then Conflict-Based Search (CBS) for collision-free
plans, benchmarks, a simple visualization and ROS 2 nodes.

Status: step 1 done (skeleton, site format, tests). Step 2 (A*) in progress.

```
cmake -S . -B build && cmake --build build -j
ctest --test-dir build --output-on-failure
./build/cfp_plan maps/site_5robots.txt
```

Design notes for each step are in `docs/`.
