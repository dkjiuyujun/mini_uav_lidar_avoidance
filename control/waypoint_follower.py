"""Deterministic movement of a position setpoint along a validated route."""

from math import dist


class WaypointFollower:
    def __init__(self, route, speed, reach_radius=0.20, max_lead=0.40):
        if len(route) < 2 or speed <= 0:
            raise ValueError("A route needs at least two points and a positive speed.")
        self.route = route
        self.speed = speed
        self.reach_radius = reach_radius
        self.max_lead = max_lead
        self.index = 1
        self.progress = 0.0
        self.done = False

    def update(self, position, seconds):
        start, end = self.route[self.index - 1:self.index + 1]
        length = dist(start, end)
        if self.progress >= length and dist(position, end) <= self.reach_radius:
            if self.index == len(self.route) - 1:
                self.done = True
            else:
                self.index += 1
                self.progress = 0.0
            return end
        if self.done or length == 0:
            return end
        dx, dy = (end[0] - start[0]) / length, (end[1] - start[1]) / length
        observed = (position[0] - start[0]) * dx + (position[1] - start[1]) * dy
        limit = min(length, max(0.0, observed) + self.max_lead)
        self.progress = min(self.progress + self.speed * max(seconds, 0.0), limit)
        return (start[0] + dx * self.progress, start[1] + dy * self.progress)
