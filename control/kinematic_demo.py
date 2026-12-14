"""Execute the plan in an ideal 2D integrator for an offline check."""

from math import ceil, dist

from control.waypoint_follower import WaypointFollower
from planner.grid_astar import segment_clearance


def simulate(scenario, route, step_seconds=0.05):
    follower = WaypointFollower(route, scenario.speed)
    route_length = sum(dist(a, b) for a, b in zip(route, route[1:]))
    limit = ceil(route_length / (scenario.speed * step_seconds)) + 4 * len(route)
    trace = [route[0]]
    for _ in range(limit):
        next_position = follower.update(trace[-1], step_seconds)
        gap = segment_clearance(trace[-1], next_position, scenario.circles)
        if gap <= scenario.clearance:
            raise ValueError("The simulated movement violated the obstacle clearance.")
        trace.append(next_position)
        if follower.done:
            return trace
    raise ValueError("The simulated movement did not finish.")
