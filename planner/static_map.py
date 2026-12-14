"""Read the obstacle footprints from the existing Gazebo world."""

import json
from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree


@dataclass(frozen=True)
class Circle:
    name: str
    east: float
    north: float
    radius: float


@dataclass(frozen=True)
class Scenario:
    world_file: Path
    world_name: str
    start: tuple
    goal: tuple
    bounds: tuple
    grid: float
    clearance: float
    height: float
    speed: float
    circles: tuple


def translation(element):
    pose = element.find("pose")
    if pose is None:
        return (0.0, 0.0)
    values = tuple(map(float, pose.text.split()))
    if len(values) != 6 or any(values[3:]) or pose.get("relative_to"):
        raise ValueError("This demo expects axis-aligned, parent-relative SDF poses.")
    return values[:2]


def load_scenario(config_path, *, read_obstacles=True):
    config_path = Path(config_path).resolve()
    config = json.loads(config_path.read_text(encoding="utf-8"))
    world_file = config_path.parent.parent / config["world_file"]
    if not read_obstacles:
        return Scenario(
            world_file, world_file.stem, tuple(config["start_enu_m"]),
            tuple(config["goal_enu_m"]), tuple(config["bounds_enu_m"]),
            config["grid_m"], config["clearance_m"], config["height_m"], config["cruise_speed_mps"], (),
        )

    world = ElementTree.parse(world_file).getroot().find("world")
    if world is None:
        raise ValueError("SDF is missing its world element.")
    circles = []
    for model in world.findall("model"):
        if model.findtext("static", "").strip().lower() != "true":
            continue
        model_east, model_north = translation(model)
        for link in model.findall("link"):
            link_east, link_north = translation(link)
            for collision in link.findall("collision"):
                geometry = collision.find("geometry")
                if geometry is None or geometry.find("plane") is not None:
                    continue
                shape = next(iter(geometry))
                if shape.tag not in {"cylinder", "cone", "sphere"}:
                    raise ValueError(f"Unsupported obstacle shape: {shape.tag}")
                east, north = translation(collision)
                circles.append(Circle(
                    model.attrib["name"], model_east + link_east + east,
                    model_north + link_north + north, float(shape.findtext("radius")),
                ))
    if not circles:
        raise ValueError("No static obstacle collisions found in the SDF world.")
    return Scenario(
        world_file, world.attrib["name"], tuple(config["start_enu_m"]),
        tuple(config["goal_enu_m"]), tuple(config["bounds_enu_m"]),
        config["grid_m"], config["clearance_m"], config["height_m"],
        config["cruise_speed_mps"], tuple(circles),
    )
