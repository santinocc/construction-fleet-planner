# Step 2: A* for one robot

Shortest path for one robot on the static site grid, ignoring other robots.
Code: `include/cfp/astar.hpp` (interface) and `src/astar.cpp` (implementation).
Tests: `ctest --test-dir build -R "AStar|Manhattan" --output-on-failure`

## How it works
A* explores cells in order of **f = g + h**:
- **g** is the exact cost from the start to this cell (moves so far).
- **h** is a guess of the cost left to the goal. Here: Manhattan distance |dx| + |dy|.

It keeps an **open list** of cells to look at, always takes the one with the lowest f,
and from it tries the 4 neighbours. If a neighbour can be reached more cheaply than
before, its g and parent are updated and it is pushed onto the open list. When the goal
comes off the open list, the path is rebuilt by following parent links back to the start.

## Design choices and trade-offs

**Manhattan heuristic.** With 4-connected moves of cost 1, a robot needs at least
|dx| + |dy| moves, so Manhattan never overestimates (admissible). It also never drops by
more than 1 per move (consistent). With a consistent heuristic, the first time a cell
leaves the open list its g is already the lowest possible, which is what makes A* optimal
and lets it skip a closed set. Euclidean distance would also be admissible but weaker
(smaller guesses), so A* would explore more cells for the same answer.

**`std::priority_queue` with lazy deletion.** The standard priority queue can't lower
the priority of an entry already inside it (no "decrease-key"). Instead, a cheaper route
pushes a new entry and the old one stays. Each entry remembers the g it was pushed with;
when an entry comes out with a g worse than the best known, it is stale and skipped.
Cost: the queue can hold duplicates, so memory is O(pushes) instead of O(cells). On a
4-connected grid each cell can be improved only a few times, so this is small. A binary
heap with decrease-key would avoid duplicates but needs an index map and more code.

**Flat arrays for g and parent, indexed by `grid.index(cell)`.** One allocation each,
O(1) access, no hashing, cache friendly. Cost: O(W x H) memory even if the search
touches few cells. For a construction-site grid (a few thousand to a few hundred
thousand cells) that is at most a few MB. On a huge, mostly unexplored map an
`unordered_map` would use less memory but be slower per access.

**Tie-breaking toward larger g.** Many cells often share the same f. On an open grid
going corner to corner, every cell in the rectangle between them has the same f.
Preferring the entry with the larger g (further along its path) makes A* run straight
at the goal. Measured on `maps/site_5robots.txt`, robot r1: 108 cells expanded without
this rule, 25 with it. The path length is the same; only the work changes.
The test `TieBreakingKeepsDiagonalSearchNarrow` guards this.

**Stop when the goal is popped, not when it is first pushed.** A cell's g when first
pushed might not be its best; a cheaper route can still turn up. Once the goal is the
lowest-f entry, nothing left in the open list can lead to a cheaper path.

**Unreachable goal.** The open list empties after every reachable cell was tried, and
the function returns `found == false` with the number of cells it expanded.

## Complexity (W x H grid, N = W x H cells)
- Time: O(N log N) in the worst case: each cell is pushed a bounded number of times,
  and each push or pop on the heap costs O(log N).
- Memory: O(N) for the g and parent arrays, plus the open list.
- In practice, with a good heuristic and tie-breaking, it expands close to just the
  cells on the path (25 cells for a 24-move path above).

## Why A* matters for the next step
CBS (step 4) runs a low-level search per robot many times, each with extra
"don't be at cell X at time T" constraints. Step 3 extends this A* with time, so the
same choices (heuristic, lazy deletion, tie-breaking) carry over directly.
