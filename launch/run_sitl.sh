#!/usr/bin/env bash
set -eo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
export PYTHONNOUSERSITE=1
export GZ_PARTITION=mini_uav_lidar_avoidance
px4_root="${PX4_ROOT:-$HOME/PX4-Autopilot}"

case "${1:-}" in
  gazebo)
    world_file=$(python3 -B -c 'from planner.static_map import load_scenario; print(load_scenario("config/scenario.json", read_obstacles=False).world_file)')
    config="$px4_root/src/modules/simulation/gz_bridge/server.config"
    if [[ ! -f "$config" || ! -d "$px4_root/Tools/simulation/gz/models/x500" ]]; then
      echo "PX4 Gazebo model files are missing under $px4_root."
      echo "In the PX4 repository, initialize its Gazebo models submodule first."
      exit 1
    fi
    export GZ_SIM_SERVER_CONFIG_PATH="$config"
    overlay="${LIDAR_RUNTIME:?Start the lidar project with demo.launch.py}"
    world_file="$overlay/${world_file##*/}"
    export GZ_SIM_RESOURCE_PATH="$overlay/models:$px4_root/Tools/simulation/gz/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
    px4_plugins="$px4_root/build/px4_sitl_default/src/modules/simulation/gz_plugins"
    export GZ_SIM_SYSTEM_PLUGIN_PATH="$px4_plugins${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
    exec gz sim -r "$world_file"
    ;;
  px4)
    world_and_pose=$(python3 -B -c '
from planner.static_map import load_scenario
s = load_scenario("config/scenario.json", read_obstacles=False)
print(s.world_name)
print(f"{s.start[0]},{s.start[1]},0.3,0,0,0")
')
    mapfile -t values <<< "$world_and_pose"
    px4_build="$px4_root/build/px4_sitl_default"
    px4_bridge="$px4_build/src/modules/simulation/gz_bridge"
    if [[ ! -x "$px4_build/bin/px4" || ! -d "$px4_bridge" ]]; then
      echo "Build PX4 SITL first: cd $px4_root && make px4_sitl gz_x500" >&2
      exit 1
    fi
    cd -- "$px4_bridge"
    export PX4_GZ_STANDALONE=1
    export PX4_GZ_WORLD="${values[0]}"
    export PX4_GZ_MODEL_POSE="${values[1]}"
    export PX4_SIM_MODEL=gz_x500 GZ_IP=127.0.0.1
    exec "$px4_build/bin/px4"
    ;;
  agent|fly|bridge)
    # ROS setup may run a completion helper. Avoid the pip user launcher
    # while PYTHONNOUSERSITE is active, then restore user tools as a fallback.
    IFS=: read -r -a path_entries <<< "$PATH"
    system_paths=()
    user_paths=()
    for entry in "${path_entries[@]}"; do
      case "$entry" in
        "$HOME/.local/bin"|"$HOME/.local/bin/") user_paths+=("$entry") ;;
        *) system_paths+=("$entry") ;;
      esac
    done
    export PATH="$(IFS=:; printf '%s' "${system_paths[*]}")"
    source /opt/ros/jazzy/setup.bash
    px4_ws="${PX4_ROS_WS:-$HOME/ros2_px4_ws}"
    if [[ -f "$px4_ws/install/local_setup.bash" ]]; then
      source "$px4_ws/install/local_setup.bash"
    fi
    for entry in "${user_paths[@]}"; do
      export PATH="$PATH:$entry"
    done
    if [[ "$1" == bridge ]]; then
      bridge_prefix=$(ros2 pkg prefix ros_gz_bridge)
      exec "$bridge_prefix/lib/ros_gz_bridge/parameter_bridge" '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
    fi
    if [[ "$1" == agent ]]; then
      if ! command -v MicroXRCEAgent >/dev/null; then
        echo "MicroXRCEAgent is missing. Install or source the agent in the PX4 ROS workspace."
        exit 1
      fi
      exec MicroXRCEAgent udp4 -p 8888
    fi
    if [[ "${2:-}" != --execute ]]; then
      echo "With a local PX4 SITL instance running, pass fly --execute to start the simulated route."
      exit 2
    fi
    exec python3 -B -m control.lidar_sitl --execute
    ;;
  *)
    echo "Usage: bash launch/run_sitl.sh {gazebo|px4|agent|bridge|fly --execute}"
    exit 2
    ;;
esac
