import heapq
import math
import random
import time


class Node:
    def __init__(self, pos, parent=None):
        self.pos = pos
        self.parent = parent
        self.g = 0
        self.h = 0
        self.f = 0

    def __lt__(self, other):
        return self.f < other.f


def make_map(n, prob):
    grid = []
    for i in range(n):
        row = []
        for j in range(n):
            if random.random() < prob:
                row.append(1)   # obstacle
            else:
                row.append(0)
        grid.append(row)
    return grid


def euclidean(a, b):
    return math.sqrt((a[0]-b[0])**2 + (a[1]-b[1])**2)


def astar_path(grid, start, goal):
    rows, cols = len(grid), len(grid[0])

    if grid[start[0]][start[1]] == 1 or grid[goal[0]][goal[1]] == 1:
        return None, 0

    open_list = []
    visited = set()

    start_node = Node(start)
    heapq.heappush(open_list, start_node)

    expanded = 0

    moves = [
        (0,1,1), (0,-1,1), (1,0,1), (-1,0,1),
        (1,1,1.414), (1,-1,1.414), (-1,1,1.414), (-1,-1,1.414)
    ]

    while open_list:
        curr = heapq.heappop(open_list)
        expanded += 1

        if curr.pos == goal:
            path = []
            while curr:
                path.append(curr.pos)
                curr = curr.parent
            return path[::-1], expanded

        visited.add(curr.pos)

        for dx, dy, cost in moves:
            nx = curr.pos[0] + dx
            ny = curr.pos[1] + dy
            nxt = (nx, ny)

            if nx < 0 or ny < 0 or nx >= rows or ny >= cols:
                continue
            if grid[nx][ny] == 1:
                continue
            if nxt in visited:
                continue

            node = Node(nxt, curr)
            node.g = curr.g + cost
            node.h = euclidean(nxt, goal)
            node.f = node.g + node.h

            skip = False
            for existing in open_list:
                if existing.pos == node.pos and existing.g <= node.g:
                    skip = True
                    break

            if not skip:
                heapq.heappush(open_list, node)

    return None, expanded


def sense_area(curr_pos, real_map, known_map, radius):
    r, c = len(real_map), len(real_map[0])
    x, y = curr_pos

    found_new = False

    for i in range(max(0, x-radius), min(r, x+radius+1)):
        for j in range(max(0, y-radius), min(c, y+radius+1)):
            if known_map[i][j] != real_map[i][j]:
                known_map[i][j] = real_map[i][j]
                if real_map[i][j] == 1:
                    found_new = True

    return found_new


def is_path_valid(path, known_map):
    for x, y in path:
        if known_map[x][y] == 1:
            return False
    return True


SIZE = 70
START = (0, 0)
GOAL = (69, 69)
SENSOR = 5

print(f"Grid: {SIZE}x{SIZE} | Sensor range: {SENSOR}")

real_map = make_map(SIZE, 0.25)
real_map[START[0]][START[1]] = 0
real_map[GOAL[0]][GOAL[1]] = 0

known_map = [[0]*SIZE for _ in range(SIZE)]

pos = START
actual_path = [pos]

replans = 0
total_nodes = 0

sense_area(pos, real_map, known_map, SENSOR)

route, nodes = astar_path(known_map, pos, GOAL)
total_nodes += nodes

if not route:
    print("goal unreachable at start")

else:
    success = False

    while pos != GOAL:
        pos = route[1]
        actual_path.append(pos)
        route.pop(0)

        if pos == GOAL:
            success = True
            break

        changed = sense_area(pos, real_map, known_map, SENSOR)

        if changed and not is_path_valid(route, known_map):
            replans += 1
            route, nodes = astar_path(known_map, pos, GOAL)
            total_nodes += nodes

            if not route:
                break

    print("\n Results are: ")

    if success:
        print("Status: SUCCESS")
    else:
        print("Status: FAILED (blocked mid-way)")

    dist = 0
    for i in range(len(actual_path)-1):
        dist += euclidean(actual_path[i], actual_path[i+1])

    print("Distance travelled:", round(dist, 2))
    print("Replans:", replans)
    print("Total nodes expanded:", total_nodes)