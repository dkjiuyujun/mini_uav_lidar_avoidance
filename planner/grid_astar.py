"""Plan in east/north metres and check every segment against obstacle outlines."""

from heapq import heappop, heappush
from math import dist, floor, inf


def segment_distance(start, end, point):
    dx, dy = end[0] - start[0], end[1] - start[1]
    length_squared = dx * dx + dy * dy
    if not length_squared:
        return dist(start, point)
    progress = ((point[0] - start[0]) * dx + (point[1] - start[1]) * dy) / length_squared
    progress = min(1.0, max(0.0, progress))
    return dist((start[0] + progress * dx, start[1] + progress * dy), point)


def segment_clearance(start, end, circles):
    return min(
        (segment_distance(start, end, (circle.east, circle.north)) - circle.radius
         for circle in circles),
        default=inf,
    )


def plan(scenario):
    origin_x, limit_x, origin_y, limit_y = scenario.bounds
    grid = scenario.grid
    if grid <= 0 or scenario.clearance < 0:
        raise ValueError("Grid spacing must be positive and clearance non-negative.")
    width = floor((limit_x - origin_x) / grid)
    height = floor((limit_y - origin_y) / grid)

    def to_grid(point):
        return (round((point[0] - origin_x) / grid), round((point[1] - origin_y) / grid))

    def to_world(cell):
        return (origin_x + cell[0] * grid, origin_y + cell[1] * grid)

    def clear(start, end):
        return segment_clearance(start, end, scenario.circles) > scenario.clearance

    for name, point in (("Start", scenario.start), ("Goal", scenario.goal)):
        if not (origin_x <= point[0] <= limit_x and origin_y <= point[1] <= limit_y):
            raise ValueError(f"{name} is outside the planning area.")
        if not clear(point, point):
            raise ValueError(f"{name} is inside the obstacle clearance area.")

    if clear(scenario.start, scenario.goal):
        return [scenario.start, scenario.goal]

    start, goal = to_grid(scenario.start), to_grid(scenario.goal)
    if not (clear(scenario.start, to_world(start)) and clear(to_world(goal), scenario.goal)):
        raise ValueError("Increase endpoint clearance or use a finer grid.")

    frontier = [(0.0, 0.0, start)]
    costs = {start: 0.0}
    parents = {}
    offsets = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]

    while frontier:
        _, cost, current = heappop(frontier)
        if cost != costs[current]:
            continue
        if current == goal:
            return simplify(rebuild(parents, start, goal, scenario, to_world), clear)
        for dx, dy in offsets:
            neighbor = (current[0] + dx, current[1] + dy)
            if not (0 <= neighbor[0] <= width and 0 <= neighbor[1] <= height):
                continue
            new_cost = cost + dist(current, neighbor)
            if new_cost >= costs.get(neighbor, inf) or not clear(to_world(current), to_world(neighbor)):
                continue
            parents[neighbor] = current
            costs[neighbor] = new_cost
            heappush(frontier, (new_cost + dist(neighbor, goal), new_cost, neighbor))
    raise ValueError("No path satisfies the requested obstacle clearance.")


def rebuild(parents, start, goal, scenario, to_world):
    cells = [goal]
    while cells[-1] != start:
        cells.append(parents[cells[-1]])
    points = [scenario.start, *(to_world(cell) for cell in reversed(cells)), scenario.goal]
    return [point for index, point in enumerate(points) if not index or point != points[index - 1]]


def simplify(points, clear):
    route = [points[0]]
    current = 0
    while current < len(points) - 1:
        for index in range(len(points) - 1, current, -1):
            if clear(points[current], points[index]):
                route.append(points[index])
                current = index
                break
    return route
