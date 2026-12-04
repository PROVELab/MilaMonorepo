#!/usr/bin/env bash
# Open the five recurring remote sessions from README.md on this laptop.
#
# Usage:
#   tools/launch_fusion_terminals.sh --config /path/to/fusion-terminals.conf
#
# The config is shell syntax and may contain private host details. Keep the
# real config outside Git; tools/fusion-terminals.conf.example is a template.

set -euo pipefail

SCRIPT_PATH="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)/$(basename -- "${BASH_SOURCE[0]}")"

die() {
    printf 'error: %s\n' "$*" >&2
    exit 1
}

usage() {
    cat <<'EOF'
Usage:
  launch_fusion_terminals.sh --config FILE
  launch_fusion_terminals.sh FILE

Opens five local terminal windows, each connected to the configured remote
host through SSH.  A password is deliberately not stored or read by this
script: by default it prompts once, then the five windows reuse that SSH
connection.

Options:
  --config FILE       Configuration file (required)
  --list              Print the five session names without opening windows
  -h, --help          Show this help
EOF
}

CONFIG_FILE=""
MODE="launch"
SESSION=""

while (($#)); do
    case "$1" in
        --config)
            (($# >= 2)) || die '--config needs a file path'
            CONFIG_FILE="$2"
            shift 2
            ;;
        --session)
            (($# >= 2)) || die '--session needs a session name'
            SESSION="$2"
            shift 2
            ;;
        --list)
            MODE="list"
            shift
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            if [[ -z "$CONFIG_FILE" ]]; then
                CONFIG_FILE="$1"
                shift
            else
                die "unexpected argument: $1"
            fi
            ;;
    esac
done

[[ -n "$CONFIG_FILE" ]] || {
    usage >&2
    exit 2
}
[[ -f "$CONFIG_FILE" ]] || die "configuration file not found: $CONFIG_FILE"
CONFIG_FILE="$(cd -- "$(dirname -- "$CONFIG_FILE")" && pwd)/$(basename -- "$CONFIG_FILE")"

# The configuration is deliberately a shell file so paths and comments are
# easy to maintain. Only source a configuration file you trust.
# shellcheck disable=SC1090
source "$CONFIG_FILE"

require_setting() {
    local name="$1"
    [[ -n "${!name:-}" ]] || die "missing required setting $name in $CONFIG_FILE"
}

for setting in REMOTE_USER REMOTE_HOST REMOTE_SSH_PORT REMOTE_ISAACSIM_DIR \
    DETECTOR_WEIGHTS ISAAC_SIGNAL_PORT ISAAC_STREAM_PORT ROS_DOMAIN_ID \
    RMW_IMPLEMENTATION; do
    require_setting "$setting"
done

# The usual Linux layout is /home/<SSH user>. Set REMOTE_HOME explicitly in
# the config only when the remote account uses a different home directory.
: "${REMOTE_HOME:=/home/$REMOTE_USER}"
: "${REMOTE_PERCEPTION_DIR:=$REMOTE_HOME/MilaMonorepo/autonomous_drive_stack/perception}"
: "${PIXI_MANIFEST:=$REMOTE_HOME/mila-ros-env/pixi.toml}"
: "${REMOTE_FUSION_EXECUTABLE:=$REMOTE_HOME/mila-fusion-build/mila_ros}"
: "${REMOTE_LANE_DIR:=$REMOTE_HOME/MilaMonorepo/autonomous_drive_stack/lane_detection}"
: "${REMOTE_OBJECT_GRID_EXECUTABLE:=$REMOTE_HOME/mila-fusion-build/mila_object_grid}"

: "${PIXI_COMMAND:=pixi}"
: "${VIEWER_PORT:=8765}"
: "${VIEWER_MODE:=cones}"
: "${LANE_BACKEND:=clrernet_pt}"
: "${LANE_MODEL_SRC:=$REMOTE_HOME/clrernet_pt/src}"
: "${LANE_MODEL_CHECKPOINT:=$REMOTE_HOME/clrernet_pt/clrernet_culane_dla34_ema.pth}"
: "${LANE_MODEL_CONF:=0.15}"
: "${LANE_RATE_HZ:=10.0}"
: "${LANE_FUSION_POINTS_PER_LANE:=30}"
: "${LANE_FUSION_POINT_BOX_PIXELS:=12.0}"
: "${LANE_OBJECT_DIMENSION:=0.25}"
: "${ENABLE_OBJECT_GRID:=false}"
: "${SSH_IDENTITY_FILE:=}"
: "${SSH_EXTRA_OPTIONS:=}"
: "${SSH_REUSE_CONNECTION:=true}"
: "${SSH_CONTROL_PATH:=${XDG_RUNTIME_DIR:-/tmp}/mila-fusion-ssh-%C}"
: "${TERMINAL_EMULATOR:=auto}"

case "$VIEWER_MODE" in
    cones|lanes) ;;
    *) die 'VIEWER_MODE must be either "cones" or "lanes"' ;;
esac

case "$ENABLE_OBJECT_GRID" in
    true|false) ;;
    *) die 'ENABLE_OBJECT_GRID must be either "true" or "false"' ;;
esac

quote() {
    printf '%q' "$1"
}

ros_environment() {
    printf 'export ROS_DOMAIN_ID=%s; export RMW_IMPLEMENTATION=%s' \
        "$(quote "$ROS_DOMAIN_ID")" "$(quote "$RMW_IMPLEMENTATION")"
}

pixi_run() {
    printf '%s run --manifest-path %s' \
        "$(quote "$PIXI_COMMAND")" "$(quote "$PIXI_MANIFEST")"
}

ssh_args() {
    local connection_mode="${1:-client}"
    SSH_ARGS=(-o ServerAliveInterval=30 -o ServerAliveCountMax=3 -p "$REMOTE_SSH_PORT")
    if [[ -n "$SSH_IDENTITY_FILE" ]]; then
        SSH_ARGS+=(-i "$SSH_IDENTITY_FILE")
    fi
    # For example: SSH_EXTRA_OPTIONS='-J jump-host.example -o ConnectTimeout=10'
    if [[ -n "$SSH_EXTRA_OPTIONS" ]]; then
        local extra=()
        read -r -a extra <<< "$SSH_EXTRA_OPTIONS"
        SSH_ARGS+=("${extra[@]}")
    fi
    if [[ "$SSH_REUSE_CONNECTION" == true ]]; then
        case "$connection_mode" in
            client)
                SSH_ARGS+=(-o ControlMaster=auto -o "ControlPath=$SSH_CONTROL_PATH")
                ;;
            master)
                SSH_ARGS+=(-o ControlMaster=yes -o ControlPersist=10m \
                    -o "ControlPath=$SSH_CONTROL_PATH")
                ;;
            check)
                SSH_ARGS+=(-o ControlMaster=no -o "ControlPath=$SSH_CONTROL_PATH")
                ;;
            *) die "unknown SSH connection mode: $connection_mode" ;;
        esac
    fi
}

ensure_master_connection() {
    [[ "$SSH_REUSE_CONNECTION" == true ]] || return 0

    ssh_args check
    if ssh "${SSH_ARGS[@]}" -O check "$REMOTE_USER@$REMOTE_HOST" \
        >/dev/null 2>&1; then
        return 0
    fi

    printf 'Opening one reusable SSH connection to %s@%s...\n' \
        "$REMOTE_USER" "$REMOTE_HOST"
    # With password authentication, this is the single prompt. The five
    # terminal sessions below reuse the authenticated connection for 10 min.
    ssh_args master
    ssh "${SSH_ARGS[@]}" -MNf "$REMOTE_USER@$REMOTE_HOST"
}

session_body() {
    local env pixi
    env="$(ros_environment)"
    pixi="$(pixi_run)"

    case "$1" in
        isaac)
            cat <<EOF
cd $(quote "$REMOTE_ISAACSIM_DIR") || exit
$env
ISAAC_STREAM_IP="\$(tailscale ip -4)"
if [[ -z "\$ISAAC_STREAM_IP" ]]; then
    echo 'Could not determine the remote Tailscale IPv4 address.' >&2
    exit 1
fi
./isaac-sim.streaming.sh \\
  --/exts/omni.kit.livestream.app/primaryStream/publicIp="\$ISAAC_STREAM_IP" \\
  --/exts/omni.kit.livestream.app/primaryStream/signalPort=$(quote "$ISAAC_SIGNAL_PORT") \\
  --/exts/omni.kit.livestream.app/primaryStream/streamPort=$(quote "$ISAAC_STREAM_PORT")
EOF
            ;;
        detector)
            cat <<EOF
cd $(quote "$REMOTE_PERCEPTION_DIR") || exit
$env
$pixi python detector_node.py --ros-args -p weights:=$(quote "$DETECTOR_WEIGHTS")
EOF
            ;;
        fusion)
            cat <<EOF
$env
$pixi $(quote "$REMOTE_FUSION_EXECUTABLE") --ros-args \\
  -p lane_object_dimension:=$(quote "$LANE_OBJECT_DIMENSION")
EOF
            ;;
        viewer)
            if [[ "$VIEWER_MODE" == cones ]]; then
                cat <<EOF
cd $(quote "$REMOTE_PERCEPTION_DIR") || exit
$env
$pixi python three_camera_viewer.py
EOF
            else
                cat <<EOF
cd $(quote "$REMOTE_LANE_DIR") || exit
$env
if [[ ! -d $(quote "$LANE_MODEL_SRC") ]]; then
    echo "Lane model source is missing: $LANE_MODEL_SRC" >&2
    echo 'Install the CLRerNet checkout and set LANE_MODEL_SRC in the launcher config.' >&2
    exit 1
fi
if [[ ! -f $(quote "$LANE_MODEL_CHECKPOINT") ]]; then
    echo "Lane model checkpoint is missing: $LANE_MODEL_CHECKPOINT" >&2
    echo 'Download the checkpoint and set LANE_MODEL_CHECKPOINT in the launcher config.' >&2
    exit 1
fi
$pixi python lane_clr_node_v5.py --ros-args \\
  -r __ns:=/front \\
  -p backend:=$(quote "$LANE_BACKEND") \\
  -p image_topic:=/camera/front/image_raw \\
  -p info_topic:=/camera/front/camera_info \\
  -p rate_hz:=$(quote "$LANE_RATE_HZ") \\
  -p model.src:=$(quote "$LANE_MODEL_SRC") \\
  -p model.checkpoint:=$(quote "$LANE_MODEL_CHECKPOINT") \\
  -p model.conf:=$(quote "$LANE_MODEL_CONF") \\
  -p fusion.points_per_lane:=$(quote "$LANE_FUSION_POINTS_PER_LANE") \\
  -p fusion.point_box_pixels:=$(quote "$LANE_FUSION_POINT_BOX_PIXELS") &
lane_pid=\$!
sleep 3
if ! kill -0 "\$lane_pid" 2>/dev/null; then
    wait "\$lane_pid"
    exit \$?
fi
cleanup_lane() {
    kill "\$lane_pid" 2>/dev/null || true
    wait "\$lane_pid" 2>/dev/null || true
}
trap cleanup_lane EXIT INT TERM
cd $(quote "$REMOTE_PERCEPTION_DIR") || exit
echo 'Lane-overlay viewer: magenta = raw model lane pixels; metric lane colours are uncalibrated.'
$pixi python three_camera_viewer.py --ros-args \\
  -r /camera/front/image_raw:=/front/lane_clr/debug
EOF
            fi
            ;;
        object-grid)
            cat <<EOF
$env
if [[ ! -x $(quote "$REMOTE_OBJECT_GRID_EXECUTABLE") ]]; then
    echo "Object-grid executable is missing: $REMOTE_OBJECT_GRID_EXECUTABLE" >&2
    echo 'Pull the integration branch on the 5070 and build target mila_object_grid first.' >&2
    exit 1
fi
$pixi $(quote "$REMOTE_OBJECT_GRID_EXECUTABLE") --ros-args \\
  -p lane_object_dimension:=$(quote "$LANE_OBJECT_DIMENSION")
EOF
            ;;
        inspect)
            cat <<EOF
$env
cd $(quote "$REMOTE_PERCEPTION_DIR") || exit
echo 'Inspection shell ready.'
echo 'Examples:'
echo "  $pixi ros2 topic list"
echo "  $pixi ros2 topic echo /detections/right --once"
echo "  $pixi ros2 topic echo /fusion/detections --once"
exec bash -i
EOF
            ;;
        *) die "unknown session: $1" ;;
    esac
}

session_title() {
    case "$1" in
        isaac) echo '1 — Isaac Sim streaming' ;;
        detector) echo '2 — Cone detector' ;;
        fusion) echo '3 — Fusion node' ;;
        viewer)
            if [[ "$VIEWER_MODE" == lanes ]]; then
                echo '4 — Lane-overlay camera viewer'
            else
                echo '4 — Three-camera viewer'
            fi
            ;;
        inspect) echo '5 — Topic inspection' ;;
        object-grid) echo '6 — Path-Creation object grid' ;;
    esac
}

run_session() {
    local name="$1" body remote_command status
    body="$(session_body "$name")"
    # Keep a useful interactive remote shell after Ctrl+C stops a long-running
    # process. The inspection session already execs an interactive shell.
    if [[ "$name" != inspect ]]; then
        body+=$'\nstatus=$?\nprintf "\\nProcess exited with status %s. Remote shell remains open.\\n" "$status"\nexec bash -i'
    fi
    remote_command="bash -lc $(quote "$body")"

    ssh_args
    printf 'Connecting to %s@%s for %s...\n' \
        "$REMOTE_USER" "$REMOTE_HOST" "$(session_title "$name")"
    # -tt lets a password prompt and the post-command interactive shell work.
    ssh -tt "${SSH_ARGS[@]}" "$REMOTE_USER@$REMOTE_HOST" "$remote_command"
}

if [[ -n "$SESSION" ]]; then
    run_session "$SESSION"
    exit 0
fi

SESSIONS=(isaac detector fusion viewer inspect)
if [[ "$ENABLE_OBJECT_GRID" == true ]]; then
    SESSIONS+=(object-grid)
fi
if [[ "$MODE" == list ]]; then
    for item in "${SESSIONS[@]}"; do
        session_title "$item"
    done
    exit 0
fi

ensure_master_connection

spawn_terminal() {
    local name="$1" title
    title="$(session_title "$name")"
    case "$TERMINAL_EMULATOR" in
        auto)
            if command -v gnome-terminal >/dev/null 2>&1; then
                gnome-terminal --title="$title" -- "$SCRIPT_PATH" --config "$CONFIG_FILE" --session "$name" &
            elif command -v konsole >/dev/null 2>&1; then
                konsole --new-window -p "tabtitle=$title" -e "$SCRIPT_PATH" --config "$CONFIG_FILE" --session "$name" &
            elif command -v x-terminal-emulator >/dev/null 2>&1; then
                x-terminal-emulator -e "$SCRIPT_PATH" --config "$CONFIG_FILE" --session "$name" &
            else
                die 'no supported terminal emulator found; set TERMINAL_EMULATOR or install gnome-terminal/konsole'
            fi
            ;;
        gnome-terminal)
            gnome-terminal --title="$title" -- "$SCRIPT_PATH" --config "$CONFIG_FILE" --session "$name" &
            ;;
        konsole)
            konsole --new-window -p "tabtitle=$title" -e "$SCRIPT_PATH" --config "$CONFIG_FILE" --session "$name" &
            ;;
        x-terminal-emulator)
            x-terminal-emulator -e "$SCRIPT_PATH" --config "$CONFIG_FILE" --session "$name" &
            ;;
        *) die "unsupported TERMINAL_EMULATOR: $TERMINAL_EMULATOR" ;;
    esac
}

for item in "${SESSIONS[@]}"; do
    spawn_terminal "$item"
done

printf 'Opened %s terminals for %s.\n' "${#SESSIONS[@]}" "$REMOTE_HOST"
printf 'Isaac WebRTC: %s:%s (media port %s)\n' \
    "$REMOTE_HOST" "$ISAAC_SIGNAL_PORT" "$ISAAC_STREAM_PORT"
printf 'Camera viewer: http://%s:%s\n' "$REMOTE_HOST" "$VIEWER_PORT"
if [[ "$ENABLE_OBJECT_GRID" == true ]]; then
    printf 'Object-grid viewer (start separately): http://%s:8766\n' "$REMOTE_HOST"
fi
