import heapq
import math
import random
import time


class Cell:
    def __init__(self, pos, parent=None):
        self.pos = pos
        self.parent = parent
        self.g = 0   
        self.h = 0   
        self.f = 0   

    def __lt__(self, other):
        return self.f < other.f


def make_grid(n, level):
    
    levels = {
        'Low': 0.1,
        'Medium': 0.2,
        'High': 0.3
    }
    p = levels.get(level, 0.1)

    grid = []
    for i in range(n):
        row = []
        for j in range(n):
            if random.random() < p:
                row.append(1)   
            else:
                row.append(0)
        grid.append(row)

    return grid


def heuristic(a, b):
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)


def run_astar(grid, start, goal):
    rows, cols = len(grid), len(grid[0])

    if grid[start[0]][start[1]] == 1 or grid[goal[0]][goal[1]] == 1:
        return None, 0, 0

    open_heap = []
    visited = set()

    start_node = Cell(start)
    heapq.heappush(open_heap, start_node)

    expanded = 0

    moves = [
        (0,1,1), (0,-1,1), (1,0,1), (-1,0,1),
        (1,1,1.414), (1,-1,1.414), (-1,1,1.414), (-1,-1,1.414)
    ]

    while open_heap:
        curr = heapq.heappop(open_heap)
        expanded += 1

        if curr.pos == goal:
            path = []
            total_cost = curr.g

            while curr:
                path.append(curr.pos)
                curr = curr.parent

            return path[::-1], total_cost, expanded

        visited.add(curr.pos)

        for dx, dy, step_cost in moves:
            nx = curr.pos[0] + dx
            ny = curr.pos[1] + dy
            nxt = (nx, ny)

            if nx < 0 or ny < 0 or nx >= rows or ny >= cols:
                continue

            if grid[nx][ny] == 1:
                continue

            if nxt in visited:
                continue

            new_node = Cell(nxt, curr)
            new_node.g = curr.g + step_cost
            new_node.h = heuristic(nxt, goal)
            new_node.f = new_node.g + new_node.h

            skip = False
            for node in open_heap:
                if node.pos == new_node.pos and node.g <= new_node.g:
                    skip = True
                    break

            if skip:
                continue

            heapq.heappush(open_heap, new_node)

    return None, 0, expanded   # no path found

SIZE = 70

print("--- UGV Mission Control ---")
print(f"Map Size: {SIZE}x{SIZE} (Coordinates range from 0 to {SIZE-1})")

try:
    sx = int(input("Enter START X coordinate: "))
    sy = int(input("Enter START Y coordinate: "))
    gx = int(input("Enter GOAL X coordinate: "))
    gy = int(input("Enter GOAL Y coordinate: "))

    if not (0 <= sx < SIZE and 0 <= sy < SIZE and
            0 <= gx < SIZE and 0 <= gy < SIZE):
        print("Coordinates out of range. Using default values.")
        START = (0, 0)
        GOAL = (69, 69)
    else:
        START = (sx, sy)
        GOAL = (gx, gy)

except ValueError:
    print("Invalid input. Using default Start(0,0) and Goal(69,69).")
    START = (0, 0)
    GOAL = (69, 69)


for level in ['Low', 'Medium', 'High']:
    print(f"\n--- {level} Obstacle Density ---")

    grid = make_grid(SIZE, level)

    grid[START[0]][START[1]] = 0
    grid[GOAL[0]][GOAL[1]] = 0

    if START == GOAL:
        print("Start and Goal are the same.")
        continue

    t1 = time.time()
    path, cost, expanded = run_astar(grid, START, GOAL)
    t2 = time.time()

    if path:
        print("Status: SUCCESS")
        print("Path length:", round(cost, 2))
        print("Nodes expanded:", expanded)
        print("Time taken:", round(t2 - t1, 6), "seconds")
        print("Path found:", "Yes")

        print("\nPath Trace (Coordinates):")

        if len(path) > 15:
            trace = " -> ".join(f"({r},{c})" for r, c in path[:5]) + \
                    " ... [TRUNCATED] ... -> " + \
                    " -> ".join(f"({r},{c})" for r, c in path[-5:])
        else:
            trace = " -> ".join(f"({r},{c})" for r, c in path)

        print(trace)

    else:
        print("Status: FAILED (blocked)")
        print("Nodes expanded:", expanded)
        print("Time taken:", round(t2 - t1, 6), "seconds")
        print("Path found:", "No")