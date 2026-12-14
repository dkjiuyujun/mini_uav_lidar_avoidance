"""Start the Gazebo, PX4 SITL, DDS and route demo processes together."""

import atexit
import json
import os
import subprocess
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_prefix

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess
from launch.actions import LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration


def prepare_simulation(_context):
    running = subprocess.run(
        ["pgrep", "-a", "-u", str(os.getuid()), "-x", "px4"],
        capture_output=True, text=True, check=False,
    )
    if running.returncode == 0:
        raise RuntimeError(
            "An existing PX4 process is running. Stop the old SITL terminal and retry. "
            f"Processes:\n{running.stdout.strip()}"
        )
    if running.returncode != 1:
        raise RuntimeError(f"Could not check for running PX4 processes: {running.stderr.strip()}")
    get_package_prefix("ros_gz_bridge")
    root = Path(__file__).resolve().parents[1]
    px4 = Path(os.environ.get("PX4_ROOT", Path.home() / "PX4-Autopilot"))
    task = json.loads((root / "config/scenario.json").read_text(encoding="utf-8"))
    runtime = tempfile.TemporaryDirectory(prefix="x500-lidar-")
    atexit.register(runtime.cleanup)
    subprocess.run([
        "/usr/bin/python3", str(root / "simulation/prepare_lidar.py"),
        str(px4 / "Tools/simulation/gz/models"),
        str(px4 / "src/modules/simulation/gz_bridge/server.config"),
        str(root / task["world_file"]), runtime.name,
    ], check=True)
    return [SetEnvironmentVariable("LIDAR_RUNTIME", runtime.name)]


def stop_on_exit(event, context):
    if context.is_shutdown:
        return []
    return [EmitEvent(event=Shutdown(
        reason=f"{event.process_name} exited with code {event.returncode}. Check its log above."
    ))]


def on_route_exit(event, context):
    if context.is_shutdown:
        return []
    if event.returncode == 0:
        return [LogInfo(msg="SITL route finished. Press Ctrl+C when done viewing Gazebo.")]
    return stop_on_exit(event, context)


def generate_launch_description():
    launch_dir = Path(__file__).resolve().parent
    script = str(launch_dir / "run_sitl.sh")
    gazebo = ExecuteProcess(
        cmd=["bash", script, "gazebo"], name="gazebo", output="screen"
    )
    agent = ExecuteProcess(
        cmd=["bash", script, "agent"], name="dds_agent", output="screen"
    )
    qgc = ExecuteProcess(
        cmd=["/usr/bin/python3", "-B", str(launch_dir / "qgc_relay.py")],
        condition=IfCondition(LaunchConfiguration("windows_qgc")),
        name="windows_qgc", output="screen",
    )
    px4 = ExecuteProcess(
        cmd=["bash", script, "px4"], name="px4_sitl", output="screen"
    )
    bridge = ExecuteProcess(
        cmd=["bash", script, "bridge"], name="lidar_bridge", output="screen"
    )
    route = ExecuteProcess(
        cmd=["bash", script, "fly", "--execute"], name="avoidance_route",
        additional_env={"PX4_READY_TIMEOUT": "300"}, output="screen",
    )

    watched = (gazebo, agent, qgc, px4, bridge)
    handlers = [
        RegisterEventHandler(OnProcessExit(target_action=process, on_exit=stop_on_exit))
        for process in watched
    ]
    handlers.append(RegisterEventHandler(
        OnProcessExit(target_action=route, on_exit=on_route_exit)
    ))
    return LaunchDescription([
        DeclareLaunchArgument("windows_qgc", default_value="false",
                              description="Relay MAVLink to Windows QGroundControl on WSL NAT."),
        OpaqueFunction(function=prepare_simulation), *handlers, *watched, route,
    ])
