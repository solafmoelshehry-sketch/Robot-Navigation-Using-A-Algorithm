"""
Robot Navigation and Pathfinding Using A* Search Algorithm
Fundamentals of AI (CF321) - Project 1

Run:
    python main.py

Uses only Python's standard library (Tkinter).
"""

import heapq
import random
import tkinter as tk
from tkinter import messagebox


ROWS = 20
COLS = 30
CELL_SIZE = 28
ANIMATION_DELAY = 18  # milliseconds between explored cells


class RobotNavigationApp:
    COLORS = {
        "background": "#101827",
        "panel": "#172235",
        "grid": "#26364d",
        "empty": "#f3f6fb",
        "wall": "#34445d",
        "start": "#20a879",
        "goal": "#e05260",
        "frontier": "#f6c85f",
        "explored": "#80b9ed",
        "path": "#9b82e8",
        "text": "#edf3fb",
        "muted": "#a9b8cc",
        "button": "#29415f",
        "button_active": "#42658e",
    }

    def __init__(self, root):
        self.root = root
        self.root.title("Robot Navigation | A* Search")
        self.root.configure(bg=self.COLORS["background"])
        self.root.resizable(False, False)

        self.start = (1, 1)
        self.goal = (18, 28)
        self.obstacles = set()
        self.explored_order = []
        self.final_path = []
        self.mode = tk.StringVar(value="wall")
        self.is_animating = False
        self.animation_job = None
        self.explored_count = 0
        self.path_cost = None
        self.cell_rectangles = {}

        self._build_interface()
        self.draw_grid()
        self._update_status("Choose obstacles, then click Run A* Search.")

    def _build_interface(self):
        header = tk.Frame(self.root, bg=self.COLORS["background"])
        header.pack(fill="x", padx=18, pady=(15, 8))

        tk.Label(
            header, text="ROBOT NAVIGATION", bg=self.COLORS["background"],
            fg=self.COLORS["text"], font=("Segoe UI", 20, "bold")
        ).pack(anchor="w")
        tk.Label(
            header, text="Pathfinding with Artificial Intelligence • A* Search Algorithm",
            bg=self.COLORS["background"], fg=self.COLORS["muted"],
            font=("Segoe UI", 10)
        ).pack(anchor="w", pady=(2, 0))

        body = tk.Frame(self.root, bg=self.COLORS["background"])
        body.pack(padx=18, pady=8)

        self.canvas = tk.Canvas(
            body, width=COLS * CELL_SIZE, height=ROWS * CELL_SIZE,
            bg=self.COLORS["empty"], highlightthickness=0
        )
        self.canvas.grid(row=0, column=0, rowspan=2)
        self.canvas.bind("<Button-1>", self._on_grid_click)
        self.canvas.bind("<B1-Motion>", self._on_grid_drag)

        side = tk.Frame(body, bg=self.COLORS["panel"], width=245, padx=14, pady=13)
        side.grid(row=0, column=1, sticky="n", padx=(14, 0))
        side.grid_propagate(False)

        tk.Label(side, text="CONTROLS", bg=self.COLORS["panel"],
                 fg=self.COLORS["text"], font=("Segoe UI", 11, "bold")).pack(anchor="w", pady=(0, 9))

        self.mode_buttons = {}
        for value, label in [
            ("wall", "Draw obstacle"),
            ("start", "Set start point"),
            ("goal", "Set goal point"),
            ("erase", "Erase obstacle"),
        ]:
            btn = tk.Button(
                side, text=label, command=lambda v=value: self._set_mode(v),
                bg=self.COLORS["button"], fg=self.COLORS["text"],
                activebackground=self.COLORS["button_active"], activeforeground="white",
                relief="flat", font=("Segoe UI", 9), padx=8, pady=7, cursor="hand2"
            )
            btn.pack(fill="x", pady=3)
            self.mode_buttons[value] = btn

        tk.Frame(side, bg=self.COLORS["grid"], height=1).pack(fill="x", pady=11)

        tk.Button(
            side, text="▶  Run A* Search", command=self.run_search,
            bg="#16845f", fg="white", activebackground="#116c4d",
            relief="flat", font=("Segoe UI", 10, "bold"), pady=9, cursor="hand2"
        ).pack(fill="x", pady=3)

        tk.Button(
            side, text="Random obstacles", command=self.random_obstacles,
            bg=self.COLORS["button"], fg=self.COLORS["text"],
            activebackground=self.COLORS["button_active"], activeforeground="white",
            relief="flat", font=("Segoe UI", 9), pady=8, cursor="hand2"
        ).pack(fill="x", pady=3)

        tk.Button(
            side, text="Clear obstacles", command=self.clear_obstacles,
            bg=self.COLORS["button"], fg=self.COLORS["text"],
            activebackground=self.COLORS["button_active"], activeforeground="white",
            relief="flat", font=("Segoe UI", 9), pady=8, cursor="hand2"
        ).pack(fill="x", pady=3)

        tk.Button(
            side, text="Reset board", command=self.reset_board,
            bg="#78424c", fg="white", activebackground="#633640",
            relief="flat", font=("Segoe UI", 9), pady=8, cursor="hand2"
        ).pack(fill="x", pady=3)

        tk.Frame(side, bg=self.COLORS["grid"], height=1).pack(fill="x", pady=11)
        tk.Label(side, text="RESULTS", bg=self.COLORS["panel"],
                 fg=self.COLORS["text"], font=("Segoe UI", 11, "bold")).pack(anchor="w")

        self.cost_value = self._metric(side, "Path cost")
        self.explored_value = self._metric(side, "Nodes explored")
        self.path_value = self._metric(side, "Path length")

        tk.Frame(side, bg=self.COLORS["grid"], height=1).pack(fill="x", pady=10)
        tk.Label(side, text="LEGEND", bg=self.COLORS["panel"],
                 fg=self.COLORS["text"], font=("Segoe UI", 10, "bold")).pack(anchor="w", pady=(0, 7))
        self._legend(side, self.COLORS["start"], "Start")
        self._legend(side, self.COLORS["goal"], "Goal")
        self._legend(side, self.COLORS["wall"], "Obstacle")
        self._legend(side, self.COLORS["explored"], "Explored node")
        self._legend(side, self.COLORS["path"], "Final path")

        footer = tk.Frame(self.root, bg=self.COLORS["background"])
        footer.pack(fill="x", padx=18, pady=(8, 14))
        self.status_label = tk.Label(
            footer, text="", bg=self.COLORS["background"],
            fg=self.COLORS["muted"], font=("Segoe UI", 9), anchor="w"
        )
        self.status_label.pack(fill="x")

        self._set_mode("wall")

    def _metric(self, parent, label):
        frame = tk.Frame(parent, bg=self.COLORS["panel"])
        frame.pack(fill="x", pady=3)
        tk.Label(frame, text=label, bg=self.COLORS["panel"],
                 fg=self.COLORS["muted"], font=("Segoe UI", 9)).pack(side="left")
        value = tk.Label(frame, text="—", bg=self.COLORS["panel"],
                         fg=self.COLORS["text"], font=("Segoe UI", 10, "bold"))
        value.pack(side="right")
        return value

    def _legend(self, parent, color, label):
        row = tk.Frame(parent, bg=self.COLORS["panel"])
        row.pack(fill="x", pady=2)
        swatch = tk.Canvas(row, width=13, height=13, bg=self.COLORS["panel"], highlightthickness=0)
        swatch.pack(side="left", padx=(0, 7))
        swatch.create_rectangle(1, 1, 12, 12, fill=color, outline=color)
        tk.Label(row, text=label, bg=self.COLORS["panel"],
                 fg=self.COLORS["muted"], font=("Segoe UI", 9)).pack(side="left")

    def _set_mode(self, mode):
        self.mode.set(mode)
        for key, button in self.mode_buttons.items():
            button.configure(
                bg=self.COLORS["button_active"] if key == mode else self.COLORS["button"]
            )
        self._update_status(f"Mode: {mode.replace('_', ' ').title()} — click or drag on the grid.")

    def _cell_from_event(self, event):
        col = event.x // CELL_SIZE
        row = event.y // CELL_SIZE
        if 0 <= row < ROWS and 0 <= col < COLS:
            return (row, col)
        return None

    def _on_grid_click(self, event):
        cell = self._cell_from_event(event)
        if cell is not None:
            self._apply_mode(cell)

    def _on_grid_drag(self, event):
        cell = self._cell_from_event(event)
        if cell is not None and self.mode.get() in ("wall", "erase"):
            self._apply_mode(cell)

    def _apply_mode(self, cell):
        if self.is_animating:
            return
        if cell == self.start or cell == self.goal:
            return
        mode = self.mode.get()
        if mode == "wall":
            self.obstacles.add(cell)
        elif mode == "erase":
            self.obstacles.discard(cell)
        elif mode == "start":
            self.start = cell
            self.obstacles.discard(cell)
        elif mode == "goal":
            self.goal = cell
            self.obstacles.discard(cell)
        self._clear_results()
        self.draw_grid()

    def _clear_results(self):
        self.explored_order = []
        self.final_path = []
        self.explored_count = 0
        self.path_cost = None
        self.cost_value.config(text="—")
        self.explored_value.config(text="—")
        self.path_value.config(text="—")

    def draw_grid(self, explored=None, path=None):
        explored = set(explored or [])
        path = set(path or [])
        self.canvas.delete("all")
        for row in range(ROWS):
            for col in range(COLS):
                cell = (row, col)
                x1, y1 = col * CELL_SIZE, row * CELL_SIZE
                x2, y2 = x1 + CELL_SIZE, y1 + CELL_SIZE

                color = self.COLORS["empty"]
                if cell in self.obstacles:
                    color = self.COLORS["wall"]
                if cell in explored:
                    color = self.COLORS["explored"]
                if cell in path:
                    color = self.COLORS["path"]
                if cell == self.start:
                    color = self.COLORS["start"]
                if cell == self.goal:
                    color = self.COLORS["goal"]

                self.canvas.create_rectangle(
                    x1, y1, x2, y2, fill=color, outline=self.COLORS["grid"], width=1
                )
                if cell == self.start:
                    self.canvas.create_text((x1+x2)/2, (y1+y2)/2, text="S",
                                            fill="white", font=("Segoe UI", 10, "bold"))
                elif cell == self.goal:
                    self.canvas.create_text((x1+x2)/2, (y1+y2)/2, text="G",
                                            fill="white", font=("Segoe UI", 10, "bold"))

    @staticmethod
    def heuristic(a, b):
        """Manhattan distance for four-directional movement."""
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def _neighbors(self, node):
        row, col = node
        candidates = [(row-1, col), (row+1, col), (row, col-1), (row, col+1)]
        return [
            cell for cell in candidates
            if 0 <= cell[0] < ROWS
            and 0 <= cell[1] < COLS
            and cell not in self.obstacles
        ]

    def astar_search(self):
        """Return (path, explored_order), using unit movement costs."""
        frontier = []
        counter = 0
        heapq.heappush(frontier, (self.heuristic(self.start, self.goal), counter, self.start))

        came_from = {}
        g_score = {self.start: 0}
        closed = set()
        explored_order = []

        while frontier:
            _, _, current = heapq.heappop(frontier)

            if current in closed:
                continue
            closed.add(current)
            explored_order.append(current)

            if current == self.goal:
                path = [current]
                while current in came_from:
                    current = came_from[current]
                    path.append(current)
                path.reverse()
                return path, explored_order

            for neighbor in self._neighbors(current):
                tentative_g = g_score[current] + 1
                if tentative_g < g_score.get(neighbor, float("inf")):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    f_score = tentative_g + self.heuristic(neighbor, self.goal)
                    counter += 1
                    heapq.heappush(frontier, (f_score, counter, neighbor))

        return [], explored_order

    def run_search(self):
        if self.is_animating:
            return
        self._clear_results()
        path, explored = self.astar_search()
        self.explored_order = explored
        self.final_path = path
        self.explored_count = len(explored)

        if not path:
            self.draw_grid(explored=explored)
            self.explored_value.config(text=str(len(explored)))
            self._update_status("No solution found. Try removing some obstacles.")
            return

        self.path_cost = len(path) - 1
        self.cost_value.config(text=str(self.path_cost))
        self.path_value.config(text=str(len(path)))
        self.explored_value.config(text=str(len(explored)))
        self.is_animating = True
        self._update_status("A* is exploring nodes...")

        self._animation_index = 0
        self._animate_exploration()

    def _animate_exploration(self):
        if self._animation_index < len(self.explored_order):
            visible = self.explored_order[:self._animation_index + 1]
            self.draw_grid(explored=visible)
            self._animation_index += 1
            self.animation_job = self.root.after(ANIMATION_DELAY, self._animate_exploration)
        else:
            self.draw_grid(explored=self.explored_order, path=self.final_path)
            self.is_animating = False
            self.animation_job = None
            self._update_status(
                f"Path found! Cost: {self.path_cost} | Explored nodes: {self.explored_count}"
            )

    def random_obstacles(self):
        if self.is_animating:
            return
        self.obstacles.clear()
        for row in range(ROWS):
            for col in range(COLS):
                cell = (row, col)
                if cell not in (self.start, self.goal) and random.random() < 0.22:
                    self.obstacles.add(cell)
        self._clear_results()
        self.draw_grid()
        self._update_status("Random obstacles generated. Run A* Search to find a path.")

    def clear_obstacles(self):
        if self.is_animating:
            return
        self.obstacles.clear()
        self._clear_results()
        self.draw_grid()
        self._update_status("All obstacles cleared.")

    def reset_board(self):
        if self.is_animating and self.animation_job is not None:
            self.root.after_cancel(self.animation_job)
        self.is_animating = False
        self.animation_job = None
        self.start = (1, 1)
        self.goal = (18, 28)
        self.obstacles.clear()
        self._clear_results()
        self.draw_grid()
        self._update_status("Board reset to its initial state.")

    def _update_status(self, message):
        self.status_label.config(text=message)


def main():
    root = tk.Tk()
    RobotNavigationApp(root)
    root.mainloop()


if __name__ == "__main__":
    main()
