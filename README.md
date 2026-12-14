# construction-fleet-planner

Multi-robot path planning for a construction site, in C++17: a 2D site grid with
3 to 5 robots, single-robot A*, then Conflict-Based Search (CBS) for collision-free
plans, benchmarks, a simple visualization and ROS 2 nodes.

![Robots planning alone collide; CBS plans the fleet with no collisions](docs/img/demo.gif)

Status: steps 1-6 done: site format, A*, space-time A*, Conflict-Based Search,
a prioritized-planning baseline, benchmarks, the animation and ROS 2 nodes with RViz.

```
cmake -S . -B build && cmake --build build -j
ctest --test-dir build --output-on-failure
./build/cfp_plan maps/site_doorway.txt
./build/cfp_bench maps/construction_site_32.txt --robots 4,8,12,16,20 --instances 10
```

The animation and chart scripts in `tools/` need Python 3 with Pillow and matplotlib.

### ROS 2 (Jazzy), on a Mac with Docker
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
On Ubuntu 24.04 with ROS 2 Jazzy installed, run the same last four commands directly.

Design notes for each step, with the reasoning behind every choice, are in `docs/`:
`01-skeleton.md`, `02-astar.md`, `03-space-time-astar.md`, `04-cbs.md`, `05-benchmarks.md`, `06-ros2.md`.
