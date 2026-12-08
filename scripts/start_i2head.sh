#!/usr/bin/env bash
# start_i2head.sh - Start i2Head bridge and FACS expression node
# Usage: ./scripts/start_i2head.sh [config_dir] [serial_port] [baud_rate]

set -euo pipefail

REPO_ROOT="${SOP_ROBOT_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)}"
CONFIG_DIR="${1:-$REPO_ROOT/config}"
SERIAL_PORT="${2-${I2HEAD_SERIAL_PORT:-/dev/ttyACM0}}"
BAUD_RATE="${3:-${I2HEAD_BAUD_RATE:-115200}}"

if [ -f "$REPO_ROOT/install/local_setup.bash" ]; then
    # shellcheck disable=SC1091
    set +u
    source "$REPO_ROOT/install/local_setup.bash"
    set -u
fi

BRIDGE_PID=""
FACS_PID=""

cleanup() {
    trap - EXIT INT TERM
    echo "Shutting down i2Head..."
    if [ -n "$BRIDGE_PID" ]; then
        pkill -TERM -P "$BRIDGE_PID" 2>/dev/null || true
        kill "$BRIDGE_PID" 2>/dev/null || true
    fi
    if [ -n "$FACS_PID" ]; then
        pkill -TERM -P "$FACS_PID" 2>/dev/null || true
        kill "$FACS_PID" 2>/dev/null || true
    fi
    wait 2>/dev/null || true
}

trap cleanup EXIT INT TERM

if [ -n "$SERIAL_PORT" ]; then
    SERIAL_PORT_ARG="serial_port:=$SERIAL_PORT"
else
    SERIAL_PORT_ARG="serial_port:=''"
fi

echo "Starting i2Head bridge (config: $CONFIG_DIR/i2head.yaml, port: ${SERIAL_PORT:-none})..."
ros2 run inmoov_i2 i2head_bridge\
    --ros-args \
    -p "$SERIAL_PORT_ARG" \
    -p baud_rate:="$BAUD_RATE" \
    -p joint_config:="$CONFIG_DIR/i2head.yaml" \
    -p topic_name:=/i2head/joint_commands &
BRIDGE_PID=$!

sleep 1

echo "Starting i2Head FACS node (config: $CONFIG_DIR/i2head_facs.yaml)..."
ros2 run behaviour facs \
    --ros-args \
    -p facs_config:="$CONFIG_DIR/i2head_facs.yaml" \
    -p au_topic:=/facs/au \
    -p expression_topic:=/facs/expression \
    -p command_topic:=/i2head/joint_commands &
FACS_PID=$!

echo "i2Head system started."
echo ""
echo "Trigger expression:   ros2 topic pub --once /facs/expression std_msgs/msg/String \"{data: 'smile'}\""
echo "Trigger AU directly:  ros2 topic pub --once /facs/au interface/msg/FacsAU \"{au_id: 12, intensity: 0.8, priority: 2, duration_nanosecs: 300000000}\""
echo "Press Ctrl+C to stop."

wait
