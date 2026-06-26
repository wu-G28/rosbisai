#!/usr/bin/env bash
set -eo pipefail

script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
mode="mission-demo"
display_mode="mission-demo"
launch_args=()
core_marker_mode="${C15_CORE_MARKER_MODE:-apriltag}"
run_acceptance_checks=0

case "${1:-}" in
  --sim-only)
    mode="sim-only"
    display_mode="sim-only"
    ;;
  --mapping)
    mode="mapping"
    display_mode="mapping"
    ;;
  --navigation)
    mode="navigation"
    display_mode="navigation"
    ;;
  --nav-entry-local)
    mode="navigation"
    display_mode="nav-entry-local"
    ;;
  --clearing-local)
    mode="sim-only"
    display_mode="clearing-local"
    ;;
  --core-scan-local)
    mode="mission-demo"
    display_mode="core-scan-local"
    ;;
  --mission-demo|"")
    mode="mission-demo"
    display_mode="mission-demo"
    ;;
  --acceptance)
    mode="mission-demo"
    display_mode="acceptance"
    run_acceptance_checks=1
    ;;
  *)
    echo "[C15_REBUILD][ERROR] Unknown option: ${1:-}"
    echo "Usage: ./start.sh [--sim-only|--mapping|--navigation|--nav-entry-local|--clearing-local|--core-scan-local|--mission-demo|--acceptance]"
    exit 2
    ;;
esac

echo "[C15_REBUILD] Starting mode: ${display_mode}"
echo "[C15_REBUILD] Core marker mode: ${core_marker_mode}"
echo "[C15_REBUILD] Project: ${script_dir}"
echo "[C15_REBUILD] Time: $(date '+%Y-%m-%d %H:%M:%S')"

clean_previous_simulation() {
  if [ "${C15_SKIP_CLEAN_START:-0}" = "1" ]; then
    echo "[C15_REBUILD] Clean start skipped by C15_SKIP_CLEAN_START=1."
    return
  fi

  echo "[C15_REBUILD] Clean start: stopping stale Gazebo/RViz/ROS demo processes..."
  local patterns=(
    "gzserver"
    "gzclient"
    "rviz2"
    "spawn_entity.py"
    "robot_state_publisher"
    "ros2 launch factory_bringup bringup_competition.launch.py"
    "ros2 launch factory_gazebo gazebo_world.launch.py"
    "controller_server"
    "planner_server"
    "bt_navigator"
    "behavior_server"
    "velocity_smoother"
    "factory_static_map_publisher"
    "map_odom_static_tf"
    "mission_manager_node"
    "result_logger_node"
    "primary_detection_node"
    "apriltag_marker_node"
    "core_target_fusion_node"
    "sensor_topic_relay_node"
  )

  for pattern in "${patterns[@]}"; do
    pkill -f "${pattern}" >/dev/null 2>&1 || true
  done
  ros2 daemon stop >/dev/null 2>&1 || true
  sleep 1.0
}

if [ ! -f /opt/ros/humble/setup.bash ]; then
  echo "[C15_REBUILD][ERROR] ROS 2 Humble not found at /opt/ros/humble/setup.bash"
  exit 1
fi

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

if [ -f "${script_dir}/install/setup.bash" ]; then
  # shellcheck disable=SC1091
  source "${script_dir}/install/setup.bash"
else
  echo "[C15_REBUILD][ERROR] Workspace is not built yet."
  echo "Run: cd \"${script_dir}\" && colcon build --symlink-install"
  exit 1
fi

if [ -z "${LIBGL_ALWAYS_SOFTWARE+x}" ]; then
  if [ -e /dev/dxg ]; then
    export LIBGL_ALWAYS_SOFTWARE=0
    echo "[C15_REBUILD] Gazebo render: WSLg GPU path detected (/dev/dxg), software rendering disabled."
  else
    export LIBGL_ALWAYS_SOFTWARE=1
    echo "[C15_REBUILD] Gazebo render: GPU path not detected, using software rendering for compatibility."
  fi
else
  echo "[C15_REBUILD] Gazebo render: LIBGL_ALWAYS_SOFTWARE=${LIBGL_ALWAYS_SOFTWARE} (user override)."
fi
export GAZEBO_MODEL_PATH="${script_dir}/src/factory_gazebo/models:${GAZEBO_MODEL_PATH:-}"

clean_previous_simulation

if [ "${display_mode}" = "clearing-local" ]; then
  computed_spawn_args="$(python3 -m factory_bringup.push_prepare_spawn_args)"
  mapfile -t launch_args <<< "${computed_spawn_args}"
  echo "[C15_REBUILD] Clearing prepare pose: ${launch_args[*]}"
fi

if [ "${display_mode}" = "core-scan-local" ]; then
  computed_spawn_args="$(python3 -m factory_bringup.core_scan_check --print-spawn-args)"
  mapfile -t launch_args <<< "${computed_spawn_args}"
  launch_args+=("require_core_entry_status:=false")
  echo "[C15_REBUILD] Core scan start pose: ${launch_args[*]}"
fi

if [ "${run_acceptance_checks}" = "1" ]; then
  ros2 launch factory_bringup bringup_competition.launch.py mode:="${mode}" core_marker_mode:="${core_marker_mode}" "${launch_args[@]}" &
  launch_pid="$!"

  cleanup_acceptance() {
    if kill -0 "${launch_pid}" >/dev/null 2>&1; then
      kill "${launch_pid}" >/dev/null 2>&1 || true
      wait "${launch_pid}" >/dev/null 2>&1 || true
    fi
  }
  trap cleanup_acceptance EXIT INT TERM

  startup_delay="${C15_ACCEPTANCE_STARTUP_DELAY:-15}"
  gate_timeout="${C15_ACCEPTANCE_GATE_TIMEOUT:-30}"
  echo "[C15_REBUILD] Acceptance launch PID: ${launch_pid}"
  echo "[C15_REBUILD] Waiting ${startup_delay}s for Gazebo/RViz/Nav2 startup..."
  sleep "${startup_delay}"

  echo "[C15_REBUILD] Running full task chain..."
  ros2 run factory_bringup run_task_chain
  echo "[C15_REBUILD] Running mission gate check..."
  ros2 run factory_bringup check_mission_gates --timeout "${gate_timeout}"
  echo "[C15_REBUILD] Acceptance checks passed. Gazebo/RViz remain open; press Ctrl+C to stop."
  wait "${launch_pid}"
else
  ros2 launch factory_bringup bringup_competition.launch.py mode:="${mode}" core_marker_mode:="${core_marker_mode}" "${launch_args[@]}"
fi
