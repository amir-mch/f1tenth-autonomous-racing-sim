#!/usr/bin/env bash
# ==============================================================================
# F1TENTH Passive Subscriber Simulation Launcher (3D Webots + 2D Gym ROS 2)
#
# Subscribers (2 only):
#   - /controller  (ackermann_msgs/msg/AckermannDriveStamped)
#   - /vision      (std_msgs/msg/String, JSON)
#
# Publishers (raw sensors):
#   - /scan             (sensor_msgs/msg/LaserScan)
#   - /odom             (nav_msgs/msg/Odometry)
#   - /camera/image_raw (sensor_msgs/msg/Image, 3D Webots)
# ==============================================================================

set -e

WORKSPACE_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Source ROS 2 Jazzy & unified local 2D simulator workspace
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
fi

if [ -f "$WORKSPACE_DIR/sim_2d/install/setup.bash" ]; then
    source "$WORKSPACE_DIR/sim_2d/install/setup.bash"
fi

# Enable NVIDIA GPU Offload for Webots & RViz2 when available
if command -v nvidia-smi &> /dev/null && nvidia-smi &> /dev/null; then
    export __NV_PRIME_RENDER_OFFLOAD=1
    export __NV_PRIME_RENDER_OFFLOAD_PROVIDER=NVIDIA-G0
    export __GLX_VENDOR_LIBRARY_NAME=nvidia
    export __VK_LAYER_NV_optimus=NVIDIA_only
    GPU_NAME=$(nvidia-smi --query-gpu=name --format=csv,noheader 2>/dev/null | head -n 1)
    echo "🎮 GPU Offload enabled: ${GPU_NAME:-NVIDIA}"
fi

WORLD_ARAKUT="$WORKSPACE_DIR/worlds/f1tenth_circuit.wbt"
WORLD_REDBULL="$WORKSPACE_DIR/worlds/redbull_ring.wbt"
BRIDGE_SCRIPT="$WORKSPACE_DIR/scripts/ros2_f1tenth_bridge.py"
WEB_SERVER_SCRIPT="$WORKSPACE_DIR/scripts/web_teleop_slam.py"
SLAM_3D_PARAMS="$WORKSPACE_DIR/configs/slam_3d_params.yaml"
SIM2D_CONFIG="$WORKSPACE_DIR/sim_2d/src/f1tenth_gym_ros/config/sim.yaml"

print_usage() {
    echo "======================================================================"
    echo "🏎️  F1TENTH PASSIVE SUBSCRIBER SIMULATOR (3D Webots + 2D Gym ROS 2)"
    echo "======================================================================"
    echo " 3D Webots Options:"
    echo "   ./run_simulation.sh                  -> 3D ArakUT Circuit (Waiting)"
    echo "   ./run_simulation.sh --3d             -> 3D ArakUT Circuit (Waiting)"
    echo "   ./run_simulation.sh --redbull        -> 3D Red Bull Ring (Waiting)"
    echo "   ./run_simulation.sh --3d --web       -> 3D + Mobile Web Controller"
    echo "   ./run_simulation.sh --3d --slam      -> 3D + SLAM Mapping + Mobile Web"
    echo ""
    echo " 2D Gym ROS 2 Options:"
    echo "   ./run_simulation.sh --2d [map_name]  -> 2D Simulator in RViz2"
    echo "   ./run_simulation.sh --2d [map] --web -> 2D + Mobile Web Controller"
    echo "   ./run_simulation.sh --2d [map] --slam-> 2D + SLAM Mapping + Mobile Web"
    echo "     Default map: redbull_ring"
    echo "     Available maps: redbull_ring, berlin, columbia, levine,"
    echo "       levine_blocked, levine_lobby, mtl, porto, stata_basement,"
    echo "       torino, Spielberg_map"
    echo ""
    echo " Flags:"
    echo "   --web                                -> Start Mobile Web Teleop (:8080)"
    echo "   --slam                               -> Start slam_toolbox + Mobile Web"
    echo "   --web-only                           -> Start Mobile Web Teleop Server Only"
    echo ""
    echo " Interactive Mode:"
    echo "   ./run_simulation.sh                  -> Interactive menu (when no args)"
    echo ""
    echo " ROS 2 Passive Subscriber Interface:"
    echo "   Subscribers (2): /controller (AckermannDriveStamped), /vision (String)"
    echo "   Publishers  (3): /scan (LaserScan), /odom (Odometry), /camera/image_raw (Image)"
    echo "======================================================================"
}

resolve_2d_map() {
    local name="$1"
    local candidates=(
        "$WORKSPACE_DIR/maps/$name"
        "$WORKSPACE_DIR/tracks/$name/$name"
        "$WORKSPACE_DIR/sim_2d/src/f1tenth_gym_ros/maps/$name"
        "$WORKSPACE_DIR/maps/slam_maps/$name"
    )
    for base in "${candidates[@]}"; do
        if [ -f "${base}.yaml" ]; then
            if [ -f "${base}.png" ]; then
                echo "${base}|.png"
                return 0
            elif [ -f "${base}.pgm" ]; then
                echo "${base}|.pgm"
                return 0
            fi
        fi
    done
    return 1
}

list_2d_maps() {
    local seen=" "
    local ordered=()
    local f base
    for f in \
        "$WORKSPACE_DIR"/maps/*.yaml \
        "$WORKSPACE_DIR"/tracks/*/*.yaml \
        "$WORKSPACE_DIR"/sim_2d/src/f1tenth_gym_ros/maps/*.yaml \
        "$WORKSPACE_DIR"/maps/slam_maps/*.yaml; do
        [ -f "$f" ] || continue
        base="${f%.yaml}"
        if [ -f "${base}.png" ] || [ -f "${base}.pgm" ]; then
            local name
            name="$(basename "$base")"
            if [[ "$seen" != *" $name "* ]]; then
                seen+="$name "
                ordered+=("$name")
            fi
        fi
    done
    printf '%s\n' "${ordered[@]}"
}

select_2d_map() {
    local maps=()
    local m
    while IFS= read -r m; do
        [ -n "$m" ] && maps+=("$m")
    done < <(list_2d_maps)

    if [ ${#maps[@]} -eq 0 ]; then
        MAP_2D="redbull_ring"
        return 0
    fi

    echo "----------------------------------------------------------------------"
    echo "🗺️  AVAILABLE 2D MAPS:"
    echo "----------------------------------------------------------------------"
    local i
    for i in "${!maps[@]}"; do
        printf "  %2d) %s\n" $((i + 1)) "${maps[$i]}"
    done
    echo "----------------------------------------------------------------------"
    read -rp "Select 2D map [1-${#maps[@]}] (default 1: ${maps[0]}): " MAP_CHOICE
    if [ -z "$MAP_CHOICE" ]; then
        MAP_2D="${maps[0]}"
    elif [[ "$MAP_CHOICE" =~ ^[0-9]+$ ]] && [ "$MAP_CHOICE" -ge 1 ] && [ "$MAP_CHOICE" -le ${#maps[@]} ]; then
        MAP_2D="${maps[$((MAP_CHOICE - 1))]}"
    else
        MAP_2D="$MAP_CHOICE"
    fi
}

USE_2D=false
USE_WEB=false
USE_SLAM=false
WEB_ONLY=false
MAP_2D="redbull_ring"
WORLD_FILE="$WORLD_ARAKUT"

if [ $# -eq 0 ] && [ -t 0 ]; then
    echo "======================================================================"
    echo "🏎️  F1TENTH UNIFIED LAUNCHER — SELECT MODE"
    echo "======================================================================"
    echo "  1) 2D Simulator (f1tenth_gym_ros) + SLAM Mapping + Mobile Web Control"
    echo "  2) 3D Webots (ArakUT Circuit)     + SLAM Mapping + Mobile Web Control"
    echo "  3) 3D Webots (Red Bull Ring)      + SLAM Mapping + Mobile Web Control"
    echo "  4) 2D Simulator                   + Mobile Web Control (No SLAM)"
    echo "  5) 3D Webots (ArakUT Circuit)     + Mobile Web Control (No SLAM)"
    echo "  6) 2D Simulator (Passive ROS 2 Subscriber Only)"
    echo "  7) 3D Webots (ArakUT Circuit — Passive ROS 2 Subscriber Only)"
    echo "  8) 3D Webots (Red Bull Ring — Passive ROS 2 Subscriber Only)"
    echo "  9) Mobile Web Teleop & Live SLAM Map Server Only (:8080)"
    echo "======================================================================"
    read -rp "Enter choice [1-9] (default 1): " CHOICE
    CHOICE="${CHOICE:-1}"
    case "$CHOICE" in
        1)
            USE_2D=true; USE_SLAM=true; USE_WEB=true
            select_2d_map
            ;;
        2)
            WORLD_FILE="$WORLD_ARAKUT"; USE_SLAM=true; USE_WEB=true
            ;;
        3)
            WORLD_FILE="$WORLD_REDBULL"; USE_SLAM=true; USE_WEB=true
            ;;
        4)
            USE_2D=true; USE_WEB=true
            select_2d_map
            ;;
        5)
            WORLD_FILE="$WORLD_ARAKUT"; USE_WEB=true
            ;;
        6)
            USE_2D=true
            select_2d_map
            ;;
        7)
            WORLD_FILE="$WORLD_ARAKUT"
            ;;
        8)
            WORLD_FILE="$WORLD_REDBULL"
            ;;
        9)
            WEB_ONLY=true
            ;;
        *)
            echo "❌ Invalid choice: $CHOICE"
            exit 1
            ;;
    esac
fi

while [ $# -gt 0 ]; do
    case "$1" in
        --2d)
            USE_2D=true
            if [ -n "${2:-}" ] && [[ "${2:-}" != --* ]]; then
                MAP_2D="$2"
                shift
            fi
            ;;
        --3d)
            WORLD_FILE="$WORLD_ARAKUT"
            ;;
        --redbull)
            WORLD_FILE="$WORLD_REDBULL"
            ;;
        --web)
            USE_WEB=true
            ;;
        --slam)
            USE_SLAM=true
            USE_WEB=true
            ;;
        --web-only)
            WEB_ONLY=true
            ;;
        -h|--help)
            print_usage
            exit 0
            ;;
        *)
            echo "❌ Unknown option: $1"
            print_usage
            exit 1
            ;;
    esac
    shift
done

# Clean up all child background jobs on exit
cleanup() {
    echo ""
    echo "Stopping background ROS 2 / Web Teleop / SLAM processes..."
    kill $(jobs -p) 2>/dev/null || true
    pkill -f "$BRIDGE_SCRIPT" 2>/dev/null || true
    pkill -f "$WEB_SERVER_SCRIPT" 2>/dev/null || true
}
trap cleanup EXIT INT TERM

if [ "$WEB_ONLY" = true ]; then
    pkill -f "$WEB_SERVER_SCRIPT" 2>/dev/null || true
    sleep 0.2
    python3 "$WEB_SERVER_SCRIPT"
    exit 0
fi

if [ "$USE_2D" = true ]; then
    RESOLVED=$(resolve_2d_map "$MAP_2D" || true)
    if [ -z "$RESOLVED" ]; then
        echo "❌ 2D map '$MAP_2D' not found!"
        echo "Available maps:"
        echo "  maps/:    $(ls "$WORKSPACE_DIR/maps"/*.yaml 2>/dev/null | xargs -n1 basename | sed 's/\.yaml$//' | tr '\n' ' ')"
        echo "  tracks/:  $(ls "$WORKSPACE_DIR/tracks" 2>/dev/null | tr '\n' ' ')"
        echo "  sim_2d/:  $(ls "$WORKSPACE_DIR/sim_2d/src/f1tenth_gym_ros/maps"/*.yaml 2>/dev/null | xargs -n1 basename | sed 's/\.yaml$//' | tr '\n' ' ')"
        exit 1
    fi
    MAP_BASE="${RESOLVED%|*}"
    MAP_EXT="${RESOLVED#*|}"
    echo "🗺️  Launching 2D F1TENTH Gym ROS 2 (map: $MAP_2D -> $MAP_BASE$MAP_EXT)..."
    sed -i "s|map_path:.*|map_path: '$MAP_BASE'|g" "$SIM2D_CONFIG"
    sed -i "s|map_img_ext:.*|map_img_ext: '$MAP_EXT'|g" "$SIM2D_CONFIG"

    if [ "$USE_WEB" = true ] && [ -f "$WEB_SERVER_SCRIPT" ]; then
        pkill -f "$WEB_SERVER_SCRIPT" 2>/dev/null || true
        sleep 0.2
        python3 "$WEB_SERVER_SCRIPT" &
    fi

    if [ "$USE_SLAM" = true ]; then
        echo "🧭 SLAM Mode enabled (slam_toolbox online_async + Mobile Web Teleop)..."
        ros2 launch f1tenth_gym_ros gym_slam_launch.py
    else
        ros2 launch f1tenth_gym_ros gym_bridge_launch.py
    fi
    exit 0
fi

print_usage
echo " World: $WORLD_FILE"
echo " ROS 2 Distro: ${ROS_DISTRO:-jazzy}"

# Start ROS 2 Jazzy bridge in background if ROS 2 is available
if command -v ros2 &> /dev/null && [ -f "$BRIDGE_SCRIPT" ]; then
    pkill -f "$BRIDGE_SCRIPT" 2>/dev/null || true
    sleep 0.2
    export F1TENTH_USE_EXTERNAL_BRIDGE=1
    echo "📡 Starting ROS 2 Jazzy Bridge (/controller, /vision <- | -> /scan, /odom, /camera/image_raw)..."
    python3 "$BRIDGE_SCRIPT" &
fi

# Start SLAM Toolbox + RViz2 in 3D SLAM mode
if [ "$USE_SLAM" = true ] && command -v ros2 &> /dev/null && [ -f "$SLAM_3D_PARAMS" ]; then
    echo "🧭 Starting 3D SLAM Toolbox (online_async) + RViz2..."
    ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$SLAM_3D_PARAMS" use_sim_time:=false &
    if [ -f "$WORKSPACE_DIR/sim_2d/src/f1tenth_gym_ros/launch/gym_bridge.rviz" ]; then
        rviz2 -d "$WORKSPACE_DIR/sim_2d/src/f1tenth_gym_ros/launch/gym_bridge.rviz" &
    fi
fi

# Start Mobile Web Teleop & Live Map Server if requested
if [ "$USE_WEB" = true ] && [ -f "$WEB_SERVER_SCRIPT" ]; then
    pkill -f "$WEB_SERVER_SCRIPT" 2>/dev/null || true
    sleep 0.2
    python3 "$WEB_SERVER_SCRIPT" &
fi

# Launch Webots
echo "Opening Webots R2025a..."
webots "$WORLD_FILE"
