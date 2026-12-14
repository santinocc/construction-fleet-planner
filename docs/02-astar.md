# Step 2: A* for one robot

Goal: shortest path for one robot on the static grid, ignoring other robots.
Interface: `include/cfp/astar.hpp`. Your code goes in `src/astar.cpp`.
Run only these tests: `ctest --test-dir build -R "AStar|Manhattan" --output-on-failure`

## The pieces, in order
1. **`manhattan(a, b)`**: the heuristic. Test: `Manhattan.Basics`.
2. **Input checks**: throw `std::invalid_argument` if start or goal isn't a free cell.
   Test: `AStar.ThrowsOnInvalidStartOrGoal`.
3. **Data structures**: an open list (`std::priority_queue` that pops the lowest f),
   plus flat arrays for best known g-score and parent, indexed with `grid.index(cell)`.
4. **Main loop**: pop the best entry, skip it if it is stale, stop at the goal,
   otherwise relax each neighbour (update g and parent if the new g is lower, then push).
5. **Path rebuild**: follow parent links back from the goal, then reverse.
   Tests: all remaining `AStar.*`, including the 300 random sites checked against BFS.

## Ideas you should be able to explain afterwards
- f = g + h, and why an admissible, consistent heuristic makes A* optimal.
- Why `std::priority_queue` has no decrease-key, and how "lazy deletion" (push a
  duplicate, skip stale pops) solves that.
- Why we stop when the goal is *popped*, not when it is first *pushed*.
- Time and memory cost on a W x H grid.
