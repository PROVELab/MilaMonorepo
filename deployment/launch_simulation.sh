
#!/bin/bash
set -e

cd "$(dirname "$0")/.."

ISAAC_PATH="${ISAAC_PATH:-/opt/isaacsim}"
JETSON_IP="${JETSON_IP:-100.107.219.14}"

MODE="${1:-local}"
PERSON="${2:-}"

# Validate launch mode
case "$MODE" in
    local)
        ;;
    remote)
        case "$PERSON" in
            t)
                SIGNAL_PORT=49000
                STREAM_PORT=47800
                ;;
            n)
                SIGNAL_PORT=48000
                STREAM_PORT=47000
                ;;
            *)
                echo "Select user: t (tomj) or n (nicolash)"
                exit 1
                ;;
        esac
        ;;
    *)
        echo "Usage: $0 local"
        echo "Usage: $0 remote [t|n]"
        exit 1
        ;;
esac

# Configure ROS 2
unset ROS_DISCOVERY_SERVER

export ROS_DOMAIN_ID=0
export ROS_DISTRO=jazzy
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

ROS_PATH="$ISAAC_PATH/exts/isaacsim.ros2.core/jazzy"

export LD_LIBRARY_PATH="$ROS_PATH/lib:${LD_LIBRARY_PATH:-}"
export PYTHONPATH="$ROS_PATH/rclpy:${PYTHONPATH:-}"

# Start TCP sender
"$ISAAC_PATH/python.sh" \
    autonomous_drive_stack/networking/ros2_tcp_bridge.py \
    send --host "$JETSON_IP" &

SENDER_PID=$!

# Stop sender when launcher exits
trap 'kill "$SENDER_PID" 2>/dev/null || true' EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Launch Isaac Sim
cd "$ISAAC_PATH"

if [ "$MODE" = "remote" ]; then

    ISAAC_STREAM_IP="$(tailscale ip -4)"

    echo "Streaming IP: $ISAAC_STREAM_IP"
    echo "Signal port: $SIGNAL_PORT"
    echo "Stream port: $STREAM_PORT"

    ./isaac-sim.streaming.sh \
        --/exts/omni.kit.livestream.app/primaryStream/publicIp="$ISAAC_STREAM_IP" \
        --/exts/omni.kit.livestream.app/primaryStream/signalPort="$SIGNAL_PORT" \
        --/exts/omni.kit.livestream.app/primaryStream/streamPort="$STREAM_PORT" \
        --enable isaacsim.ros2.bridge

else

    ./isaac-sim.sh \
        --enable isaacsim.ros2.bridge

fi

