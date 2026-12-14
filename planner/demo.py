"""Run the route planner with no ROS or Gazebo dependency."""

import argparse
from pathlib import Path

from control.kinematic_demo import simulate
from planner.grid_astar import plan, segment_clearance
from planner.static_map import load_scenario


def write_svg(path, scenario, route):
    xmin, xmax, ymin, ymax = scenario.bounds
    scale = 34
    margin = 38
    width = (xmax - xmin) * scale + 2 * margin
    height = (ymax - ymin) * scale + 2 * margin

    def project(east, north):
        return margin + (east - xmin) * scale, margin + (ymax - north) * scale

    parts = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width} {height}">',
        '<rect width="100%" height="100%" fill="#f5f8fb"/>',
        '<g font-family="sans-serif" font-size="14" fill="#12263a">',
        '<text x="38" y="25" font-weight="bold">X500 route around three static trees</text>',
    ]
    for circle in scenario.circles:
        x, y = project(circle.east, circle.north)
        for radius, color in ((circle.radius + scenario.clearance, "#f3d8b3"),
                              (circle.radius, "#397d61")):
            parts.append(f'<circle cx="{x}" cy="{y}" r="{radius * scale}" fill="{color}"/>')
    points = " ".join(f"{x},{y}" for x, y in (project(*point) for point in route))
    parts.append(f'<polyline points="{points}" fill="none" stroke="#1455bc" stroke-width="3"/>')
    for index, point in enumerate(route):
        x, y = project(*point)
        label = "Start" if index == 0 else "Goal" if index == len(route) - 1 else f"W{index}"
        parts.append(f'<circle cx="{x}" cy="{y}" r="4" fill="#1455bc"/>')
        parts.append(f'<text x="{x + 7}" y="{y - 8}">{label}</text>')
    parts.extend([
        f'<text x="38" y="{height - 12}">Green: tree footprint. Orange: clearance. East → / North ↑</text>',
        '</g></svg>',
    ])
    Path(path).write_text("\n".join(parts), encoding="utf-8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="config/scenario.json")
    parser.add_argument("--svg", type=Path)
    parser.add_argument("--simulate", action="store_true")
    args = parser.parse_args()
    try:
        scenario = load_scenario(args.config)
        route = plan(scenario)
        trace = simulate(scenario, route) if args.simulate else None
    except (OSError, ValueError) as error:
        parser.exit(1, f"Planning failed: {error}\n")
    gap = min(segment_clearance(a, b, scenario.circles) for a, b in zip(route, route[1:]))
    print(f"World: {scenario.world_name}")
    print(f"Trees: {len({circle.name for circle in scenario.circles})}")
    print(f"Planned minimum clearance: {gap:.2f} m")
    for index, (east, north) in enumerate(route):
        print(f"{index}: east={east:.2f}, north={north:.2f}, height={scenario.height:.2f} m")
    if trace:
        gap = min(segment_clearance(a, b, scenario.circles) for a, b in zip(trace, trace[1:]))
        print(f"Kinematic simulation: goal reached, {len(trace) - 1} steps, clearance {gap:.2f} m")
    if args.svg:
        write_svg(args.svg, scenario, route)
        print(f"Route preview: {args.svg}")


if __name__ == "__main__":
    main()
