# Step 5: Benchmarks, a baseline and the animation

How far does optimal CBS scale on a construction site, and what does a fast,
simple planner give up? This step adds a baseline to compare against, a 32x32
site map, a benchmark tool, a chart and a side-by-side animation.

Code: `include/cfp/prioritized.hpp`, `src/prioritized.cpp`, `apps/cfp_bench.cpp`,
`tools/plot_bench.py`, `tools/animate.py`. Maps: `maps/construction_site_32.txt`,
`maps/site_doorway.txt`. Tests: `ctest --test-dir build -R "Prioritized|BlockedFrom|Parked|TakenForGood"`.

![CBS vs. robots planning alone](img/demo.gif)

## The baseline: prioritized planning
Plan robots one at a time in a fixed order. Each robot runs space-time A* (step 3)
and treats every robot before it as a moving obstacle: it may not share a cell or
swap with one at any time, and may not enter an earlier robot's goal once that
robot has parked.

- **Cost:** one single-robot search per robot, no backtracking. Grows roughly
  linearly with the number of robots.
- **Not optimal:** an early robot takes its shortest path even if a small wait
  would save a later robot a long detour.
- **Not complete:** an early robot can park on the only way through for a later
  one. The test `EarlyParkerBlocksALaterRobotButCbsSolvesIt` builds exactly that case
  in a corridor with a side pocket: prioritized planning fails, CBS solves it by
  making the first robot wait in the pocket, and swapping the order also works.
  The order is everything, and the method never revisits it.

It is the standard baseline in the MAPF literature and close to what many real
fleet managers run (robots booking cells in a reservation table), which is why it
is the right thing to compare CBS against.

### A new kind of constraint: "blocked from t on"
A parked robot occupies its goal forever. Writing that as vertex constraints would
need one per time step with no end, so `ConstraintSet::add_blocked_from(cell, t)`
stores one entry. Effects:
- `blocks_vertex(cell, time)` is true for every `time >= t`.
- `last_vertex_time(cell)` returns `kNever`, so a robot whose goal is taken for
  good knows at once that it can never finish, and space-time A* returns "not found"
  without expanding a node (test `GoalTakenForGoodIsNotFoundWithoutSearching`).
- `max_time()` includes `t`, which keeps the horizon argument from step 3 valid:
  after the latest constraint begins, the map no longer changes.
- CBS never adds these, and `blocks_vertex` skips the extra lookup when there are
  none, so CBS pays nothing for the feature.

## The benchmark
`cfp_bench <site> --robots 4,8,... --instances 25 --time-limit 5 --csv FILE`

- **Map:** `construction_site_32.txt`, 32x32 with 875 free cells: a laydown yard
  with material stacks and 1-2 cell aisles, two tower-crane bases, and a walled
  building with four one-cell doorways and columns inside. The doorways are the
  bottlenecks that make multi-robot planning hard.
- **Tasks:** for each robot count, 25 random task sets. Starts are distinct, goals
  are distinct, and all are drawn from the largest connected area, so every robot
  can reach its goal alone. Any failure comes from robots getting in each other's
  way, which is what is being measured.
- **Reproducible:** each robot count has its own random generator (seed + count),
  so counts can run in parallel and still produce the same task sets.
- **CBS budget:** 5 s per task set (plus a 200,000-node memory guard). A run that
  stops at the limit counts as unsolved, and its time counts at the limit in the
  median. Taking the median only over solved runs would hide the failures.
- **Lower bound:** the sum of each robot's shortest path alone is written to the
  CSV, so any result can be checked against it.

## Results
`results/bench_construction_site_32.csv` (500 rows), chart `docs/img/benchmark.png`.
Run on a 4-core cloud machine, three robot counts in parallel, RelWithDebInfo.

![Benchmark chart](img/benchmark.png)

| Robots | CBS solved | CBS median | Prioritized solved | Prioritized median | Prioritized extra steps |
|---:|---:|---:|---:|---:|---:|
| 4  | 25/25 | 0.24 ms | 25/25 | 0.26 ms | 0.1 |
| 8  | 25/25 | 0.39 ms | 25/25 | 0.36 ms | 2.4 |
| 12 | 23/25 | 1.9 ms  | 25/25 | 0.68 ms | 5.9 |
| 16 | 24/25 | 1.9 ms  | 25/25 | 1.1 ms  | 7.4 |
| 20 | 21/25 | 6.2 ms  | 25/25 | 1.2 ms  | 12.4 |
| 24 | 16/25 | 42 ms   | 25/25 | 1.9 ms  | 19.1 |
| 28 | 8/25  | limit   | 25/25 | 2.3 ms  | 25.1 |
| 32 | 8/25  | limit   | 25/25 | 3.4 ms  | 49.1 |
| 36 | 1/25  | limit   | 25/25 | 4.6 ms  | 60 (1 set) |
| 40 | 0/25  | limit   | 25/25 | 4.7 ms  | - |

"Extra steps" is the average of (prioritized total - CBS total) over task sets both solved.

What it says:
- **Up to about 20 robots CBS is the right tool:** it solves most task sets in
  milliseconds and its plans are optimal. Prioritized planning's plans already cost
  2-3% more steps at 12-20 robots.
- **Between 24 and 28 robots CBS falls off a cliff:** the median jumps from 42 ms
  to the 5 s limit. That is the exponential growth of the constraint tree from step 4:
  more robots means more conflicts at the doorways, and each conflict doubles the tree.
- **Prioritized planning never failed on this map** and stays under 5 ms even at 40
  robots, but its plans get worse as the site gets busier (up to 7-8% more steps).
  It has no guarantee: the corridor test shows a case it can't solve at all.
- **Some failures at 12-16 robots** come from a few hard task sets where robots
  must get past each other at a doorway: one hard bottleneck is enough to blow up
  CBS, while the average case is still easy.

## The animation
`cfp_plan maps/site_doorway.txt --json plan.json`, then
`python3 tools/animate.py plan.json docs/img/demo.gif maps/site_doorway.txt`.

`site_doorway.txt` is a 14x9 site: a wall splits the laydown yard from the work
zone, with three ways through. Six robots cross in both directions. Planned one at
a time with A*, they collide 6 times (91 steps). CBS finds a collision-free plan
with 99 steps (8 waits or detours in total) after 452 tree nodes, in 15-20 ms.

Choices: the planner writes plain JSON and Python draws it, so the C++ library
stays free of graphics dependencies, and the same JSON can feed RViz later. Each
robot carries its number, so identity never depends on colour alone. Collisions are
recomputed in Python with the same vertex and swap rules as `conflicts.cpp`.

## Complexity
- Prioritized planning: k space-time A* searches, each over (cells x time), with a
  constraint set that grows with the earlier robots' paths. In practice a few ms.
- CBS: as in step 4, exponential in the number of conflicts in the worst case.

## Known limits and what you'd say next
- **Better CBS before more robots:** ICBS (prioritize cardinal conflicts, bypass) or
  ECBS (bounded-suboptimal, e.g. within 5% of optimal) would push the cliff much
  further. The benchmark tool is ready to measure that.
- **Smarter priorities:** order robots by path length or by bottleneck use, or
  try random restarts of the order (cheap, often fixes the corridor case).
- **One map, 25 sets per count:** enough to see the trend, not a full study. The
  standard MovingAI benchmark maps would be the next step; the site format already
  reads their map characters.
- **Timing:** measured with three runs in parallel on a shared cloud machine, so
  absolute times are rough; the gap between the two methods is what matters.
