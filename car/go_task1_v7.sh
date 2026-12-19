#!/bin/bash
WS="${WS:-/home/bianbu/racecar}"
TDIR="${TDIR:-/home/bianbu/task1-camera-Wcm32fs9}"
PLAN_FILE="${1:-${PLAN_FILE:-$TDIR/plan-v7.json}}"
FIELD_YAML="${2:-${FIELD_YAML:-$WS/src/racecar/map/field_20261031_1612.yaml}}"
LIGHT_BACKEND="${LIGHT_BACKEND:-horizontal}"
WALK_CAL="${WALK_CAL:-}"
EXTRA_ARGS="${EXTRA_ARGS:-}"
RUN_DIR="$TDIR/lap_v7_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN_DIR/cam_diag"
ln -sfn "$RUN_DIR" "$TDIR/lap_latest"

echo "[v7] PLAN=$PLAN_FILE"
echo "[v7] FIELD=$FIELD_YAML"
echo "[v7] LIGHT_BACKEND=$LIGHT_BACKEND"

pkill -INT -f "[t]ask1_ros.py" 2>/dev/null || true
pkill -TERM -f "[y]olo_traffic_light_node.py" 2>/dev/null || true
pkill -INT -f "[r]os2 bag record" 2>/dev/null || true
sleep 0.5

. /opt/ros/humble/setup.bash 2>/dev/null || . /opt/bros/humble/setup.bash 2>/dev/null
. "$WS/install/setup.bash" 2>/dev/null || . "$WS/install/local_setup.bash" 2>/dev/null

if ! pgrep -f "racecar_driver_node" >/dev/null || ! pgrep -f "lslidar_driver_node" >/dev/null || ! pgrep -f "publisher_imu_node" >/dev/null; then
  cd "$WS"
  echo "[v7] launching Run_car.launch.py ..."
  ros2 launch racecar Run_car.launch.py > "$RUN_DIR/car.log" 2>&1 &
  sleep 4
fi
pkill -9 -f "[r]f2o_laser_odometry" 2>/dev/null || true
pkill -9 -f "[m]ap_localizer.py" 2>/dev/null || true

curl -s -X POST "http://127.0.0.1:8088/api/camera?on=0&sec=600" > "$RUN_DIR/cam_off.json" || true
curl -s -X POST "http://127.0.0.1:8088/api/blackbox/start?name=task1_v7_lap&hz=20" > "$RUN_DIR/bb_start.json" || true
sleep 0.3

cd "$TDIR"
export PYTHONPATH="$TDIR:$WS:${PYTHONPATH:-}"
VIS_ARGS=(-p "light_backend:=$LIGHT_BACKEND")
if [ -n "$WALK_CAL" ]; then
  VIS_ARGS+=(-p "walk_calibration:=$WALK_CAL")
fi
TASK1_VISION_DIAG_DIR="$RUN_DIR/cam_diag" python3 -u "$TDIR/yolo_traffic_light_node.py" --ros-args \
  "${VIS_ARGS[@]}" > "$RUN_DIR/vision.log" 2>&1 &
VIS_PID=$!

ros2 bag record -o "$RUN_DIR/bag" \
  /scan /IMU_data /imu_data /tf /tf_static /localizer/tf \
  /car_cmd_vel /task1/light_frame /task1/status > "$RUN_DIR/bag.log" 2>&1 &
BAG_PID=$!

# Non-blocking wait so camera/model changes never stop launch
sleep 1.0
if ! kill -0 "$VIS_PID" 2>/dev/null; then
  echo "[v7] WARN: vision node exited early (continuing without blocking)" >&2
  cat "$RUN_DIR/vision.log" >&2 || true
fi

echo "[v7] starting task1_ros.py (armed) ..."
# shellcheck disable=SC2086
python3 -u "$TDIR/task1_ros.py" \
  "$PLAN_FILE" \
  --field "$FIELD_YAML" \
  --arm $EXTRA_ARGS 2>&1 | tee "$RUN_DIR/race.log"
RACE_RC=${PIPESTATUS[0]}
echo "RACE_EXIT rc=$RACE_RC $(date -Iseconds)" | tee "$RUN_DIR/done.txt"

sleep 1.0
kill -INT "$BAG_PID" 2>/dev/null || true
wait "$BAG_PID" 2>/dev/null || true
curl -s -X POST "http://127.0.0.1:8088/api/blackbox/stop" > "$RUN_DIR/bb_stop.json" || true
kill -TERM "$VIS_PID" 2>/dev/null || true
wait "$VIS_PID" 2>/dev/null || true
curl -s -X POST "http://127.0.0.1:8088/api/camera?on=1" > "$RUN_DIR/cam_on.json" || true
exit "$RACE_RC"
