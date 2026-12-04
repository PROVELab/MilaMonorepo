#!/bin/bash
set -e

cd "$(dirname "$0")/.."

# Configuration
MODE="${1:-perception}"
SECONDS_TO_RUN="${2:-30}"
YOLO_ENV="${YOLO_ENV:-$HOME/yolo-env}"
YOLO_MODEL="${YOLO_MODEL:-$HOME/models/cone_v11m.engine}"
SIM_IP="${SIM_IP:-100.99.16.110}"

# ROS2 environment
unset PYTHONPATH LD_LIBRARY_PATH ROS_DISCOVERY_SERVER

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=0

# Validate mode
case "$MODE" in
    perception|viewer|accuracy|performance)
        ;;
    *)
        echo "Usage: $0 [perception|viewer|accuracy|performance] [seconds]"
        exit 1
        ;;
esac

# Standalone viewer without another TCP receiver
if [ "$MODE" = "viewer" ]; then
    source "$YOLO_ENV/bin/activate"
    exec python autonomous_drive_stack/perception/three_camera_viewer.py
fi

# Start TCP receiver
/usr/bin/python3 \
    autonomous_drive_stack/networking/ros2_tcp_bridge.py \
    receive --host "$SIM_IP" &

RECEIVER_PID=$!

# Stop receiver when launcher exits
trap 'kill "$RECEIVER_PID" 2>/dev/null || true' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

sleep 1

if ! kill -0 "$RECEIVER_PID" 2>/dev/null; then
    echo "TCP receiver failed to start"
    exit 1
fi

# Activate YOLO environment
source "$YOLO_ENV/bin/activate"

# Select operation
case "$MODE" in

    perception)
        python autonomous_drive_stack/perception/launch_perception.py
        ;;

    accuracy)
        python autonomous_drive_stack/perception/benchmarking/accuracy_benchmark.py \
            --seconds "$SECONDS_TO_RUN"
        ;;

    performance)
        python autonomous_drive_stack/perception/benchmarking/performance_benchmarker.py \
            --model "$YOLO_MODEL" \
            --imgsz 1280 \
            --conf 0.10 \
            --device 0 \
            --seconds "$SECONDS_TO_RUN"
        ;;

esac
