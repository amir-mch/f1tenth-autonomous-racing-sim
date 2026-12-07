#!/usr/bin/env bash
# ==============================================================================
# F1TENTH Unified Autonomous & Manual Racing Simulation Launcher (3D + 2D)
# Simulators:
#   - 3D: Webots R2025a + ROS 2 Jazzy (ArakUT Grand Prix & Red Bull Ring)
#   - 2D: F1TENTH Gym ROS 2 + RViz2 (All maps in maps/, tracks/, sim_2d/)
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

WORLD_ARAKUT="$WORKSPACE_DIR/worlds/f1tenth_circuit.wbt"
WORLD_REDBULL="$WORKSPACE_DIR/worlds/redbull_ring.wbt"
BRIDGE_SCRIPT="$WORKSPACE_DIR/scripts/ros2_f1tenth_bridge.py"
SIM2D_CONFIG="$WORKSPACE_DIR/sim_2d/src/f1tenth_gym_ros/config/sim.yaml"

print_usage() {
    echo "======================================================================"
    echo "🏎️  F1TENTH UNIFIED RACING SIMULATION LAUNCHER (3D Webots + 2D Gym)"
    echo "======================================================================"
    echo " 3D Webots Options:"
    echo "   ./run_simulation.sh                  -> 3D ArakUT Circuit (STANDBY)"
    echo "   ./run_simulation.sh --3d             -> 3D ArakUT Circuit (STANDBY)"
    echo "   ./run_simulation.sh --redbull        -> 3D Red Bull Ring (STANDBY)"
    echo ""
    echo " 2D Gym ROS 2 Options:"
    echo "   ./run_simulation.sh --2d [map_name]  -> 2D Simulator in RViz2"
    echo "     Default map: redbull_ring"
    echo "     Available maps: redbull_ring, berlin, columbia, levine,"
    echo "       levine_blocked, levine_lobby, mtl, porto, stata_basement,"
    echo "       torino, Spielberg_map"
    echo ""
    echo " Controls inside Webots 3D:"
    echo "   [M] / [1,2,3]         -> Mode Select (1: STANDBY, 2: MANUAL, 3: SCRIPT)"
    echo "   [W/A/S/D] or Arrows   -> Manual Drive / Steer"
    echo "   [Space]               -> Emergency Stop / Lock Brakes"
    echo "   [P]                   -> Toggle Built-in AI Pilot"
    echo "======================================================================"
}

resolve_2d_map() {
    local name="$1"
    local candidates=(
        "$WORKSPACE_DIR/maps/$name"
        "$WORKSPACE_DIR/tracks/$name/$name"
        "$WORKSPACE_DIR/sim_2d/src/f1tenth_gym_ros/maps/$name"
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

USE_2D=false
MAP_2D="redbull_ring"
WORLD_FILE="$WORLD_ARAKUT"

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
    ros2 launch f1tenth_gym_ros gym_bridge_launch.py
    exit 0
fi

print_usage
echo " World: $WORLD_FILE"
echo " ROS 2 Distro: ${ROS_DISTRO:-jazzy}"

# Clean up all child background jobs on exit
cleanup() {
    echo ""
    echo "Stopping background bridge and agent processes..."
    kill $(jobs -p) 2>/dev/null || true
}
trap cleanup EXIT INT TERM

# Start ROS 2 Jazzy bridge in background if ROS 2 is available
if command -v ros2 &> /dev/null && [ -f "$BRIDGE_SCRIPT" ]; then
    echo "📡 Starting ROS 2 Jazzy Bridge in background (/scan, /odom, /drive)..."
    python3 "$BRIDGE_SCRIPT" &
fi

# Launch Webots
echo "Opening Webots R2025a..."
webots "$WORLD_FILE"
