"""Build a 2D map and plan through its observed free cells."""
from heapq import heappop, heappush
from math import ceil, cos, dist, floor, inf, isfinite, sin, sqrt

EMPTY, UNKNOWN, OCCUPIED = 0, -1, 100
NEIGHBORS = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if dx or dy]
CARDINAL = [(1, 0), (-1, 0), (0, 1), (0, -1)]


class LidarGrid:
    def __init__(self, bounds, resolution, clearance):
        xmin, xmax, ymin, ymax = bounds
        self.origin = (xmin, ymin)
        self.resolution = resolution
        self.width = ceil((xmax - xmin) / resolution)
        self.height = ceil((ymax - ymin) / resolution)
        self.free = set()
        self.hits = set()
        self.blocked = set()
        radius = ceil(clearance / resolution + sqrt(2))
        self.inflation = [
            (dx, dy) for dx in range(-radius, radius + 1)
            for dy in range(-radius, radius + 1)
            if resolution * (dx * dx + dy * dy) ** 0.5 <= clearance + resolution * sqrt(2)
        ]

    def inside(self, cell):
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def cell(self, point):
        return tuple(floor((v - start) / self.resolution)
                     for v, start in zip(point, self.origin))

    def center(self, cell):
        return tuple(start + (v + 0.5) * self.resolution
                     for v, start in zip(cell, self.origin))

    def ray_cells(self, start, end):
        steps = max(1, ceil(3 * dist(start, end) / self.resolution))
        for i in range(steps + 1):
            fraction = i / steps
            yield self.cell((start[0] + fraction * (end[0] - start[0]),
                             start[1] + fraction * (end[1] - start[1])))

    def observe(self, position, yaw, angle_min, angle_increment, ranges, range_min, range_max):
        """Position and yaw are ENU. Return the count of usable rays."""
        if (not all(isfinite(v) for v in (yaw, angle_min, angle_increment, range_min, range_max))
                or angle_increment <= 0 or not 0 <= range_min < range_max):
            return 0
        usable = 0
        for i, reading in enumerate(ranges):
            if not (range_min <= reading <= range_max or reading == inf):
                continue
            usable += 1
            hit = isfinite(reading) and reading < range_max
            length = min(reading, range_max)
            angle = yaw + angle_min + i * angle_increment
            endpoint = (position[0] + length * cos(angle), position[1] + length * sin(angle))
            end_cell = self.cell(endpoint)
            for cell in self.ray_cells(position, endpoint):
                if self.inside(cell) and (not hit or cell != end_cell):
                    self.free.add(cell)
            if hit and self.inside(end_cell) and end_cell not in self.hits:
                self.hits.add(end_cell)
                x, y = end_cell
                self.blocked.update((x + dx, y + dy) for dx, dy in self.inflation)
        return usable

    def traversable(self, cell):
        return self.inside(cell) and cell in self.free and cell not in self.blocked

    def clear(self, start, end):
        x, y = self.cell(start)
        goal_x, goal_y = self.cell(end)
        dx, dy = end[0] - start[0], end[1] - start[1]
        step_x, step_y = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
        span_x = self.resolution / abs(dx) if dx else inf
        span_y = self.resolution / abs(dy) if dy else inf
        edge_x = self.origin[0] + (x + (step_x > 0)) * self.resolution
        edge_y = self.origin[1] + (y + (step_y > 0)) * self.resolution
        next_x = (edge_x - start[0]) / dx if dx else inf
        next_y = (edge_y - start[1]) / dy if dy else inf
        while self.traversable((x, y)):
            if (x, y) == (goal_x, goal_y):
                return True
            tx = next_x if x != goal_x else inf
            ty = next_y if y != goal_y else inf
            if abs(tx - ty) <= 1e-10:
                if not (self.traversable((x + step_x, y))
                        and self.traversable((x, y + step_y))):
                    return False
                x, y = x + step_x, y + step_y
                next_x, next_y = next_x + span_x, next_y + span_y
            elif tx < ty:
                x, next_x = x + step_x, next_x + span_x
            else:
                y, next_y = y + step_y, next_y + span_y
        return False

    def can_retreat(self, start, end, *, min_gain=0.20):
        # Only use observed free space, moving away from measured returns.
        if not self.hits or not self.traversable(self.cell(end)):
            return False
        if any(not self.inside(cell) or cell not in self.free or cell in self.hits
               for cell in self.ray_cells(start, end)):
            return False
        obstacles = [self.center(cell) for cell in self.hits]
        cell_radius = self.resolution / sqrt(2)

        def clearance(point):
            return min(dist(point, obstacle) for obstacle in obstacles) - cell_radius

        initial = clearance(start)
        if initial < 0.50 or clearance(end) < initial + min_gain:
            return False
        steps = max(1, ceil(dist(start, end) / 0.05))
        minimum = max(0.50, initial - 0.04)
        return all(clearance((
            start[0] + (end[0] - start[0]) * i / steps,
            start[1] + (end[1] - start[1]) * i / steps,
        )) >= minimum for i in range(1, steps + 1))

    def retreat_waypoint(self, point, breadcrumbs, max_distance=1.5):
        for previous in reversed(breadcrumbs):
            if 0.35 <= dist(point, previous) <= max_distance and self.can_retreat(point, previous):
                return previous

        # A new return can inflate every breadcrumb. Search nearby observed
        # cells for a direct, outward escape through free space.
        x, y = self.cell(point)
        radius = ceil(max_distance / self.resolution)
        candidates = []
        for cy in range(y - radius, y + radius + 1):
            for cx in range(x - radius, x + radius + 1):
                cell = cx, cy
                if not self.traversable(cell):
                    continue
                center = self.center(cell)
                distance = dist(point, center)
                if 0.50 <= distance <= max_distance:
                    candidates.append((distance, center))
        for _, candidate in sorted(candidates, key=lambda item: abs(item[0] - 0.8)):
            if self.can_retreat(point, candidate):
                return candidate
        return None

    def route(self, position, goal, visited):
        """Prefer the goal. Otherwise choose a reachable edge of known free space."""
        start, target = self.cell(position), self.cell(goal)
        if not self.traversable(start):
            return None
        if self.clear(position, goal):
            return [position, goal], True

        queue = [(dist(start, target), 0.0, start)]
        costs = {start: 0.0}
        parents = {}
        frontier = None
        frontier_score = inf
        while queue:
            _, cost, cell = heappop(queue)
            if cost != costs[cell]:
                continue
            if cell == target and self.clear(self.center(cell), goal):
                return self._path(start, cell, position, parents, goal), True
            if cell != start and cell not in visited and self._adjoins_unknown(cell):
                score = dist(cell, target) + 0.3 * cost
                if score < frontier_score:
                    frontier, frontier_score = cell, score
            x, y = cell
            for dx, dy in NEIGHBORS:
                neighbor = (x + dx, y + dy)
                step_cost = cost + (sqrt(2) if dx and dy else 1.0)
                if step_cost >= costs.get(neighbor, inf) or not self.traversable(neighbor):
                    continue
                if dx and dy and not (self.traversable((x + dx, y)) and self.traversable((x, y + dy))):
                    continue
                costs[neighbor] = step_cost
                parents[neighbor] = cell
                heappush(queue, (step_cost + dist(neighbor, target), step_cost, neighbor))
        if frontier is not None:
            return self._path(start, frontier, position, parents, self.center(frontier)), False
        return None

    def _adjoins_unknown(self, cell):
        x, y = cell
        for dx, dy in CARDINAL:
            neighbor = (x + dx, y + dy)
            if self.inside(neighbor) and neighbor not in self.free and neighbor not in self.blocked:
                return True
        return False

    def _path(self, start, end, position, parents, finish):
        points = [finish]
        while end != start:
            points.append(self.center(end))
            end = parents[end]
        points.extend((self.center(start), position))
        points.reverse()
        route = [points[0]]
        current = 0
        while current < len(points) - 1:
            for index in range(len(points) - 1, current, -1):
                if self.clear(points[current], points[index]):
                    route.append(points[index])
                    current = index
                    break
            else:
                return None
        return route

    def values(self):
        return [
            OCCUPIED if (x, y) in self.blocked else EMPTY if (x, y) in self.free else UNKNOWN
            for y in range(self.height) for x in range(self.width)
        ]
