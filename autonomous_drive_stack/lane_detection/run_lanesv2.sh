#!/usr/bin/env bash
# run_lanes.sh -- one CLRerNet lane node per camera (front, left, right).
# Each reads /<cam>/rgb + /<cam>/camera_info and publishes /<cam>/lane_clr/debug etc.
# Camera poses come from ~/lane/poses.conf (lines: cam x y z yaw_deg pitch_deg), printed by the
# Isaac Sim pose script. Cameras missing from that file use a placeholder pose.
# Ctrl+C stops all of them.
# usage:  ~/lane/run_lanes.sh            (all three)
#         ~/lane/run_lanes.sh front      (only some)

cd "$(dirname "$0")"
NODE=lane_clr_node_v5.py
POSES=poses.conf
CAMS=("$@"); [ ${#CAMS[@]} -eq 0 ] && CAMS=(front left right)

if [ -z "$CONDA_PREFIX" ]; then echo "run 'rosenv' first"; exit 1; fi
[ -f "$NODE" ] || { echo "missing $NODE in $(pwd)"; exit 1; }

MODEL=(-p backend:=clrernet_pt
       -p model.src:=$HOME/clrernet_pt/src
       -p model.checkpoint:=$HOME/clrernet_pt/clrernet_culane_dla34_ema.pth)

f() { printf '%.4f' "$1"; }          # always a float, so ROS parameter types match

trap 'echo; echo "stopping..."; kill $(jobs -p) 2>/dev/null; wait' INT TERM
for cam in "${CAMS[@]}"; do
  read -r x y z yaw pitch < <(awk -v c="$cam" '$1==c {print $2, $3, $4, $5, $6; exit}' "$POSES" 2>/dev/null)
  if [ -z "$x" ]; then
    x=0; y=0; z=1.23; yaw=0; pitch=10
    echo "[$cam] no pose in $POSES -> placeholder pose (magenta lines still valid, metres are not)"
  else
    echo "[$cam] pose from $POSES: x=$x y=$y z=$z yaw=$yaw pitch=$pitch"
  fi
  python3 "$NODE" --ros-args -r __ns:=/$cam -r __node:=lane_$cam "${MODEL[@]}" \
      -p image_topic:=/$cam/rgb -p info_topic:=/$cam/camera_info \
      -p camera.x:=$(f $x) -p camera.y:=$(f $y) -p camera.z:=$(f $z) \
      -p camera.yaw_deg:=$(f $yaw) -p camera.pitch_deg:=$(f $pitch) &
  sleep 2          # stagger model loading
done
wait
