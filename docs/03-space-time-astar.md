# Step 3: Space-time A* with constraints

The building block for Conflict-Based Search (CBS). Plain A* (step 2) finds where a
robot goes. Space-time A* also decides **when**: it can make the robot wait, and it
obeys rules such as "not at cell (5,3) at time 7". CBS will call it again and again
with different rules until no two robots collide.

Code: `include/cfp/constraints.hpp`, `include/cfp/space_time_astar.hpp` and their `.cpp` files.
Tests: `ctest --test-dir build -R "Constraints|DistanceMap|SpaceTime" --output-on-failure`

## How it works
- A search state is **(cell, time)** instead of just a cell.
- From each state the robot can move to one of 4 neighbours **or wait** in place.
  Each step costs 1, waits included, so the cost of a plan is its arrival time.
- A successor is skipped if a constraint forbids it.
- The robot has arrived only when it is at the goal **and** no later constraint would
  push it off the goal again.
- The path is a list where `path[t]` is the robot's cell at time t. A wait shows up as
  the same cell twice in a row.

## Design choices and trade-offs

**Two kinds of constraint: vertex and edge.** These match the two ways two robots can
collide on a grid. A *vertex conflict* is two robots in the same cell at the same time.
An *edge conflict* is two robots swapping cells in the same step (passing through each
other). CBS resolves each conflict by forbidding one robot from that vertex or edge.
Edge constraints are **directed**: forbidding 1->2 does not forbid 2->1.

**Waiting costs 1, like moving.** This is the standard "sum of costs" objective: the
total time every robot spends before it is parked at its goal. It means a robot that
waits is penalised, so the planner only waits when a detour would be slower. The test
`DetoursWhenThatIsFasterThanWaiting` checks exactly that trade.

**Finishing rule: at the goal and free there forever.** If another robot will pass
through this robot's goal at time 6, arriving at time 4 and parking would cause a
collision at time 6. So the robot may only finish after the latest vertex constraint
on its goal. The test `CanOnlyFinishOnceGoalIsFreeForever` checks the robot arrives,
steps aside, and returns.

**Heuristic: exact distances from a BFS on the static grid.** One BFS from the goal
gives the true shortest distance from every cell, ignoring time. Constraints can only
make a plan longer, never shorter, so this never overestimates (admissible). It is a
much stronger guess than Manhattan around obstacles, so far fewer states are explored.
It also proves "unreachable" before searching at all (the robot is walled off).
Cost: one BFS and one int per cell per robot. CBS calls the search many times for the
same robot and goal, so it can compute this once and pass it in (`options.heuristic`).

**A "seen" set instead of g-score arrays.** In space-time, g always equals the time,
so every route to the state (cell, t) costs exactly t. The first time a state is
pushed is therefore as good as it will ever get, and later duplicates are simply
ignored. This is simpler than step 2's lazy deletion: there are never stale entries.

**Hash set keyed by `t * cells + cell`.** States are (cell, time) pairs and time has
no fixed limit, so a dense array of cells x times could be huge while the search only
touches a small part of it. A hash set stores only the states actually reached.
Cost: hashing is slower per lookup than an array index.

**A time horizon.** Because the robot can wait, time could grow forever and the search
would never give up on an impossible problem. The default limit is
*latest constraint time + number of free cells*: after the last constraint nothing
changes, and from any reachable cell the goal is fewer than "free cells" moves away.
So if a plan exists, one finishes within this limit, and the search always ends.

**Nodes kept in one pool, parents stored as indices.** Each state is stored once in a
vector; the open list holds indices. Indices stay valid when the vector grows, where
pointers would not. It also avoids one heap allocation per node.

**Constraint keys packed into 64-bit integers.** One hash lookup per check, and edges
store a 2-bit direction instead of a second cell. This check runs for every successor
of every expanded state, so it is on the hot path.

## Complexity
N = free cells, T = time horizon.
- States: at most N x T; each has at most 5 successors (4 moves + wait).
- Time: O(N T log(N T)) worst case. In practice the exact heuristic keeps it close
  to the states along the chosen path plus the few waits and detours.
- Memory: the distance map O(N), plus the states reached.

## How the tests prove it
`MatchesBruteForceWithRandomConstraints` builds 200 random sites with random vertex
and edge constraints, and compares the arrival time with a plain breadth-first search
over (cell, time), which is slow but obviously correct. On that set, 36 sites had their
arrival time changed by the constraints and 12 had no valid plan, so both the waiting
and the "impossible" paths are exercised.

## Known limits and what you'd say next
- Every state is one cell at one time step. **Safe Interval Path Planning (SIPP)**
  groups time into intervals when a cell is free and explores far fewer states. It is
  the usual answer to "how would you make the low-level search faster?"
- Robots all have the same size and speed. Different speeds would mean
  non-unit step costs and real-valued time.
