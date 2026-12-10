#!/usr/bin/env bash
#
# =============================================================================
#  AirMouse — NIDAR / Team Roxx Air Vehicles
#  Autonomous indoor search-and-mapping drone — single-command mission launcher
# =============================================================================
#
#  Radxa Dragon Q6A (Qualcomm QCS6490) + Zerodrag Strix H7 (ArduPilot) +
#  OAK-D Lite + 2D LiDAR + ROXX GCS over 5 GHz offline Wi-Fi (TP-Link Archer C6)
#
#  Usage:
#    ./run_mission.sh sitl             Full firmware+software simulation
#                                      (ArduPilot SITL + 15x15 m sim maze, no drone)
#    ./run_mission.sh hw               Live flight on the real airframe
#                                      (UART /dev/ttyHS1 @ 921600 + real OAK-D/LiDAR)
#
#  Options:
#    --build          Force a `colcon build` before launching
#    --fresh          Kill any existing 'airmouse' tmux session first
#    -h | --help      Show this help
#
#  Environment overrides:
#    ROS_DISTRO       ROS 2 distro (auto-detected: humble/jazzy/iron/rolling)
#    SITL_ARGS        Extra args for sim_vehicle.py (sitl mode)
#    SITL_CMD         Full replacement command for the SITL window (sitl mode)
#    LIDAR_CMD        2D LiDAR driver command for the 'lidar' window (hw mode)
#                     default: sllidar_ros2 RPLIDAR A1 launch (LIDAR_PORT
#                     selects the serial device, default /dev/ttyUSB0)
#
#  Everything runs inside a detached tmux session named `airmouse`:
#    [sitl]   ArduPilot SITL + MAVProxy fan-out (14550 GCS, 14551 bridge,
#             14552 vision-link, 14553 sim-harness)
#    [mission] ros2 launch airmouse_bringup mission.launch.py mode:=<hw|sitl>
#    [lidar]  real 2D LiDAR driver (hw only, if LIDAR_CMD is set)
#    [shell]  interactive shell in the workspace
#
#  ROXX GCS connection (sitl):
#    MAVLink : udp:127.0.0.1:14550     (ArduPilot SITL)
#    Telemetry/Map/Survivors UDP JSON  : udp:127.0.0.1:15000
#    MJPEG video : http://localhost:8080
#  ROXX GCS connection (hw, drone AP 192.168.0.10):
#    Telemetry/Map/Survivors UDP JSON  : udp:192.168.0.10:15000  (GCS IP in config)
#    MJPEG video : http://192.168.0.10:8080
# =============================================================================

set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SESSION="airmouse"
LOG_DIR="${WS_DIR}/log"
RUN_LOG="${LOG_DIR}/airmouse_run.log"

usage() { sed -n '2,44p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

# ---------------------------------------------------------------- argument parsing
MODE="${1:-}"
case "$MODE" in
    hw|sitl) shift || true ;;
    -h|--help|"") usage; exit 0 ;;
    *) echo "ERROR: unknown mode '$MODE' (expected 'hw' or 'sitl')" >&2; usage; exit 2 ;;
esac

DO_BUILD=0
FRESH=0
for arg in "$@"; do
    case "$arg" in
        --build) DO_BUILD=1 ;;
        --fresh) FRESH=1 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "ERROR: unknown option '$arg'" >&2; exit 2 ;;
    esac
done

log()  { printf '\033[1;36m[airmouse]\033[0m %s\n' "$*"; }
warn() { printf '\033[1;33m[airmouse]\033[0m %s\n' "$*" >&2; }
die()  { printf '\033[1;31m[airmouse]\033[0m %s\n' "$*" >&2; exit 1; }

# ---------------------------------------------------------------- toolchain checks
command -v tmux  >/dev/null 2>&1 || die "tmux not found — install with: sudo apt install tmux"
command -v ros2  >/dev/null 2>&1 || die "ros2 not found — install ROS 2 (Humble recommended) and re-run from a shell where /opt/ros/<distro>/setup.bash is sourced"

if [[ -z "${ROS_DISTRO:-}" ]]; then
    for d in humble jazzy iron rolling; do
        if [[ -f "/opt/ros/${d}/setup.bash" ]]; then ROS_DISTRO="$d"; break; fi
    done
fi
[[ -n "${ROS_DISTRO:-}" ]] || die "could not auto-detect ROS_DISTRO (set it manually, e.g. export ROS_DISTRO=humble)"
log "ROS 2 distro: ${ROS_DISTRO}"

# ---------------------------------------------------------------- source workspace
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ -f "${WS_DIR}/install/setup.bash" ]]; then
    # shellcheck disable=SC1091
    source "${WS_DIR}/install/setup.bash"
    HAVE_BUILD=1
else
    HAVE_BUILD=0
fi

if command -v colcon >/dev/null 2>&1; then HAVE_COLCON=1; else HAVE_COLCON=0; fi

if [[ "$MODE" == "hw" ]]; then
    log "hardware mode: flight controller on /dev/ttyHS1 @ 921600 baud"
    [[ -e /dev/ttyHS1 ]] || warn "/dev/ttyHS1 not present on this machine (expected on the Radxa Dragon Q6A)"
fi

if [[ "$MODE" == "sitl" ]]; then
    command -v sim_vehicle.py >/dev/null 2>&1 \
        || die "sim_vehicle.py not found — install ArduPilot SITL: https://ardupilot.org/dev/docs/sitl-simulator-software-in-the-loop.html (add its Tools/autotest to PATH)"
fi

# ---------------------------------------------------------------- build
mkdir -p "$LOG_DIR"
if [[ "$DO_BUILD" -eq 1 || "$HAVE_BUILD" -eq 0 ]]; then
    if [[ "$HAVE_COLCON" -eq 0 ]]; then
        die "colcon not found — sudo apt install python3-colcon-common-extensions"
    fi
    log "building workspace (colcon build --symlink-install)..."
    ( cd "$WS_DIR" && colcon build --symlink-install --base-paths src ) 2>&1 | tee -a "$RUN_LOG"
    # shellcheck disable=SC1091
    source "${WS_DIR}/install/setup.bash"
fi

# ---------------------------------------------------------------- tmux session
if tmux has-session -t "$SESSION" 2>/dev/null; then
    if [[ "$FRESH" -eq 1 ]]; then
        warn "killing existing tmux session '$SESSION'"
        tmux kill-session -t "$SESSION"
    else
        die "tmux session '$SESSION' already exists — attach with 'tmux attach -t $SESSION' or re-run with --fresh"
    fi
fi

# Common shell preamble inside every window: ROS + workspace env.
PREAMBLE="source /opt/ros/${ROS_DISTRO}/setup.bash && source '${WS_DIR}/install/setup.bash' && cd '${WS_DIR}'"

tmux new-session -d -s "$SESSION" -n shell -c "$WS_DIR"
tmux send-keys -t "$SESSION:shell" "${PREAMBLE} && clear && echo 'AirMouse workspace shell — session ${SESSION} (mode: ${MODE})'" C-m

LAUNCH_CMD="${PREAMBLE} && ros2 launch airmouse_bringup mission.launch.py mode:=${MODE} 2>&1 | tee -a '${RUN_LOG}'"
tmux new-window -t "$SESSION" -n mission -c "$WS_DIR"
tmux send-keys -t "$SESSION:mission" "$LAUNCH_CMD" C-m

if [[ "$MODE" == "sitl" ]]; then
    # MAVProxy fan-out:
    #   14550 -> ROXX GCS (sim_vehicle default)
    #   14551 -> airmouse_fc_bridge/mavlink_bridge_node.py (udpin)
    #   14552 -> airmouse_perception/basalt_wrapper_node.py vision link (udpin, direct VISION_POSITION_ESTIMATE)
    #   14553 -> airmouse_sim/sim_maze_harness.py ground-truth pose (udpin)
    SITL_ARGS_DEFAULT='--console --map -A "--out udp:127.0.0.1:14551 --out udp:127.0.0.1:14552 --out udp:127.0.0.1:14553"'
    SITL_WIN_CMD="${SITL_CMD:-sim_vehicle.py -v ArduCopter ${SITL_ARGS:-$SITL_ARGS_DEFAULT} -w}"
    tmux new-window -t "$SESSION" -n sitl -c "$WS_DIR"
    tmux send-keys -t "$SESSION:sitl" "$SITL_WIN_CMD" C-m
else
    # 2D LiDAR: Slamtec RPLIDAR A1 on the top deck (default driver: sllidar_ros2).
    # Override with LIDAR_CMD=... / LIDAR_PORT=... if your setup differs.
    LIDAR_CMD="${LIDAR_CMD:-ros2 launch sllidar_ros2 sllidar_a1_launch.py serial_port:=${LIDAR_PORT:-/dev/ttyUSB0} frame_id:=laser_frame}"
    if ros2 pkg prefix sllidar_ros2 >/dev/null 2>&1 || [[ -n "${LIDAR_CMD_FORCED:-}" ]]; then
        tmux new-window -t "$SESSION" -n lidar -c "$WS_DIR"
        tmux send-keys -t "$SESSION:lidar" "${PREAMBLE} && ${LIDAR_CMD}" C-m
    else
        echo "!! sllidar_ros2 not found - skipping LiDAR driver window."
        echo "   Install: apt install ros-\${ROS_DISTRO}-sllidar-ros2  (or clone"
        echo "   https://github.com/Slamtec/sllidar_ros2 into src/ and rebuild),"
        echo "   or set LIDAR_CMD to your own driver that publishes /scan."
    fi
fi

sleep 2

# ---------------------------------------------------------------- summary
HOST_IP="$(hostname -I 2>/dev/null | awk '{print $1}' || echo 127.0.0.1)"
echo
log "AirMouse stack is up in tmux session '\033[1m${SESSION}\033[0m' (mode: ${MODE})"
echo "  attach .......... tmux attach -t ${SESSION}"
echo "  windows ......... $(tmux list-windows -t "$SESSION" -F '#{window_name}' | paste -sd', ' -)"
echo "  run log ......... ${RUN_LOG}"
echo
if [[ "$MODE" == "sitl" ]]; then
    echo "  ROXX GCS MAVLink ... udp:127.0.0.1:14550   (ArduPilot SITL, native GCS backend)"
    echo "  ROXX GCS bridge ..... ws://127.0.0.1:8765    (WebSocket telemetry + commands)"
    echo "  ROXX GCS telemetry . udp:127.0.0.1:15000   (legacy JSON: pose / map / survivors S1-S6)"
    echo "  MJPEG video ........ http://${HOST_IP}:8080/stream?topic=/oak/annotated"
    echo
    echo "  Mission flow: IDLE -> ARM_TAKEOFF -> EXPLORE -> INSPECT -> ASTAR_RTL -> LAND"
    echo "  The mission auto-starts in sitl (mission_manager.auto_start=true)."
else
    echo "  ROXX GCS bridge ..... ws://192.168.0.10:8765 (WebSocket telemetry + commands)"
    echo "  ROXX GCS telemetry . udp://<GCS_IP>:15000  (legacy JSON; drone WLAN IP: 192.168.0.10)"
    echo "  MJPEG video ........ http://192.168.0.10:8080/stream?topic=/oak/annotated"
    echo
    echo "  PROPS OFF for bench tests. Mission starts on /mission/start (std_msgs/Bool true)."
fi
echo
if [[ -t 1 ]]; then
    log "attaching to tmux session (detach with Ctrl-b d)..."
    exec tmux attach -t "$SESSION"
else
    log "non-interactive shell — session left running detached."
fi
