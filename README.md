# Robot Navigation and Pathfinding Using AI Search Algorithms

**Course:** Fundamentals of AI (CF321) – Search Algorithms  
**Chosen algorithm:** A* Search  
**Programming language:** Python  
**GUI library:** Tkinter

## 1. Project Overview

This project simulates a robot navigating a two-dimensional grid. The robot must travel from a starting cell to a target cell while avoiding blocked cells (obstacles). A* Search is used to find a lowest-cost path. The graphical interface visualizes the explored nodes and the final path.

## 2. Problem Formulation

- **States:** Each cell `(row, column)` in the grid is a state.
- **Initial state:** The robot's starting cell, initially `(1, 1)`.
- **Goal state:** The destination cell, initially `(18, 28)`.
- **Actions:** Move Up, Down, Left, or Right.
- **Action cost:** Each valid move costs `1`.
- **Obstacles:** Blocked cells that the robot cannot enter.
- **Environment:** A finite `20 × 30` grid. The robot cannot move outside the grid.

## 3. Search Algorithm: A*

A* evaluates each candidate node using:

`f(n) = g(n) + h(n)`

- `g(n)`: Actual cost from the start cell to node `n`.
- `h(n)`: Estimated cost from node `n` to the goal.
- `f(n)`: Estimated total cost of a path through node `n`.

### Heuristic: Manhattan Distance

`h(n) = |row_n - row_goal| + |col_n - col_goal|`

Manhattan Distance is suitable because movement is restricted to four directions (up, down, left, and right), and diagonal movement is not allowed. It is admissible for this problem because it never overestimates the minimum remaining number of moves.

## 4. Results Displayed

After running the algorithm, the application displays:

- Whether a solution was found.
- The final path on the grid.
- **Path cost:** Number of moves in the final path.
- **Path length:** Number of cells in the final path, including start and goal.
- **Nodes explored:** Number of unique nodes removed from the priority queue and expanded by A*.

The explored nodes are animated before the final path is highlighted.

## 5. How to Run

Python 3 is required. Tkinter is included with most standard Python installations.

1. Download or clone this repository.
2. Open a terminal in the project folder.
3. Run:

   ```bash
   python main.py
   ```

No third-party Python packages are required.

## 6. How to Use the Interface

1. Select **Draw obstacle**, then click or drag over cells to add obstacles.
2. Select **Set start point** or **Set goal point**, then click a cell to move that marker.
3. Select **Erase obstacle** to remove individual obstacles.
4. Click **Run A* Search** to start the search and view the animation.
5. Use **Random obstacles** to generate a new environment.
6. Use **Clear obstacles** to remove all obstacles, or **Reset board** to restore the initial board.

## 7. Project Structure

```text
robot_navigation_astar/
├── main.py
├── README.md
└── requirements.txt
```

## 8. Notes

- The project uses four-directional movement only.
- Every valid move has the same cost (`1`).
- A* returns an optimal path for this grid setup when a path exists, because the Manhattan heuristic is admissible and consistent.
- The number of explored nodes depends on the obstacle layout and the order in which equal-priority nodes are processed.
