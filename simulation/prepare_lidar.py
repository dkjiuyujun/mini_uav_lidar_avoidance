"""Generate a temporary X500 model overlay for Gazebo Harmonic."""
import argparse
from pathlib import Path
from shutil import copytree
from xml.etree import ElementTree as ET


def prepare(models, server_config, world, output):
    base = output / "models/x500_base"
    copytree(models / "x500_base", base)
    sdf = base / "model.sdf"
    tree = ET.parse(sdf)
    link = tree.find("./model/link[@name='base_link']")
    if link is None:
        raise ValueError("PX4 x500_base/model.sdf has no base_link.")
    sensor = ET.parse(Path(__file__).with_name("lidar_sensor.sdf")).getroot()
    link.append(sensor)
    tree.write(sdf, encoding="utf-8", xml_declaration=True)

    world_tree = ET.parse(world)
    world_element = world_tree.find("./world")
    def has_sensors(element):
        return any(node.get("name") == "gz::sim::systems::Sensors"
                   or "sensors-system" in node.get("filename", "")
                   for node in element.iter("plugin"))
    if not (has_sensors(world_element) or has_sensors(ET.parse(server_config).getroot())):
        plugin = ET.SubElement(world_element, "plugin", {
            "filename": "gz-sim-sensors-system", "name": "gz::sim::systems::Sensors",
        })
        ET.SubElement(plugin, "render_engine").text = "ogre2"
    world_tree.write(output / world.name, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("models", "server_config", "world", "output"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    prepare(args.models, args.server_config, args.world, args.output)
