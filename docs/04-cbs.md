# Step 4: Conflict-Based Search (CBS)

Collision-free paths for the whole fleet with the lowest **sum of costs** (total time
all robots spend before parking at their goals). Based on Sharon, Stern, Felner and
Sturtevant, "Conflict-Based Search for Optimal Multi-Agent Pathfinding" (2015).

Code: `include/cfp/conflicts.hpp`, `include/cfp/cbs.hpp` and their `.cpp` files.
Demo: `./build/cfp_plan maps/site_5robots.txt`
Tests: `ctest --test-dir build -R "Conflicts|Cbs" --output-on-failure`

## How it works
CBS has two levels.

**Low level:** space-time A* from step 3 plans ONE robot under its own list of rules.

**High level:** a best-first search over a *constraint tree*. Each tree node holds a
list of rules (vertex and edge constraints, each for one robot) and the best plan for
every robot under those rules.
1. Root: no rules, every robot takes its own shortest path.
2. Take the node with the lowest total cost.
3. Look for the earliest collision in its plan. None: this plan is the answer.
4. Collision between robots A and B: make two children. In one, A may not be there
   (at that cell at that time, or across that edge). In the other, B may not.
5. In each child, replan only the robot that got the new rule. If it has no valid
   path, drop that child. Otherwise add it to the open list. Go to 2.

## Why the answer is optimal
- A node's cost can only go up in its children (a new rule never makes a path shorter).
- Every collision-free plan obeys at least one of the two children's rules, because
  A and B can't both be at the collision point in a valid plan. So splitting never
  throws away a valid solution.
- Nodes come out in order of cost, so the first collision-free node has the lowest
  cost of any collision-free plan.

## Design choices and trade-offs

**Split on the earliest conflict.** Simple and deterministic. The best-known
improvement (Improved CBS) first splits on *cardinal* conflicts, ones where both
children must cost more. That shrinks the tree a lot but needs extra bookkeeping
(multi-value decision diagrams). A good "what would you do next?" answer.

**Ties broken by fewer collisions.** Among nodes of equal cost, the one with fewer
collisions left is usually closer to a full solution. Cheap to compute for a small
fleet: one scan over all robot pairs and time steps.

**Each node stores its full list of rules.** Simple and independent of other nodes,
so a node can be moved out of the open list and its parent freed. Cost: copying the
list (its length is the node's depth) for each child. The alternative is a parent
pointer chain, which saves memory but keeps every ancestor alive.

**Open list as a heap in a plain `std::vector`.** `std::priority_queue` only gives
`const` access to its top, so the best node would have to be copied out, paths
included. With `std::push_heap` / `std::pop_heap` on a vector, the node is *moved*.

**Replan only the robot that changed.** The other robots' rules didn't change, so
their paths are still optimal. One low-level search per child.

**One exact-distance heuristic per robot, computed once.** Every replan of a robot
reuses the same BFS distance map from step 3.

**Parked robots still block their goal.** After a robot's path ends, it is treated as
standing on its goal forever. A robot driving through that cell later is a vertex
conflict, fixed like any other: either the driver avoids the cell, or the parked
robot's finishing time moves later (step 3's finishing rule).

**A search budget.** If no plan exists (for example, two robots swapping ends of a
1-wide corridor), the tree grows forever, because CBS can't prove there is no plan.
So it stops after `max_expansions` nodes (default 100,000) or `time_limit_s`
(default 30 s) and reports `hit_limit`. The test `ImpossibleSwapHitsTheLimit` checks
this, and the benchmarks in step 5 use it as their "failed" case.

## Results so far
| Site | Robots | Collisions with independent A* | CBS tree nodes | CBS time | Total steps |
|---|---|---|---|---|---|
| site_3robots | 3 | 3 | 3 | 0.1 ms | 51 |
| site_5robots | 5 | 2 | 5 | 0.4 ms | 94 |

On both sample sites, CBS found other routes of the same length, so the total didn't
go up. Step 5 adds denser sites where robots have to wait or detour.

**Proof of optimality in the tests.** `MatchesJointOptimumOnRandomTinySites` checks CBS
on 150 random 3x3 and 4x4 sites with 2 or 3 robots against an exact search over the
*joint* state of all robots (every robot's cell at once), which is slow but plainly
correct. 128 had a plan, 48 of those needed CBS to resolve collisions, and CBS matched
the exact optimum every time.

**The weak spot, seen in that test.** One instance with just 3 robots on a 4x4 grid
needed about 41,000 tree nodes (0.5 s): a robot parked on its goal in a dead end had
to step aside and back while others passed, and plain CBS tries many equally cheap
rule combinations before finding it. The tree size grows exponentially with the number
of interacting conflicts. That is exactly the curve the step 5 benchmarks will show.

## Complexity
- Each tree node costs one low-level search plus a conflict scan, O(k^2 T) for k
  robots and plan length T.
- The number of tree nodes is exponential in the number of conflicts that must be
  resolved in the worst case. In open space it stays tiny; in bottlenecks it explodes.

## Known limits and what you'd say next
- **Improved CBS:** split on cardinal conflicts first, plus "bypass" (take a child's
  path if it has the same cost and fewer conflicts without branching).
- **Bounded-suboptimal CBS (ECBS):** accept plans within, say, 10% of optimal to
  handle much larger fleets.
- **Prioritized planning:** plan robots one by one, each avoiding the ones before. Very
  fast, not optimal, and can fail when CBS wouldn't. A useful baseline for step 5.
