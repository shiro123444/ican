#!/bin/bash
exec 9>/tmp/task1_go_v7.lock
if ! flock -n 9; then
  echo "ERROR: another task1 race launcher is already running!"
  exit 1
fi

WS=/home/bianbu/racecar
TDIR=/home/bianbu/task1-camera-Wcm32fs9
PLAN_FILE="${1:-$TDIR/plan-v7.json}"
RUN_DIR="$TDIR/lap_v7_$(date +%Y%m%d_%H%M%S)"
mkdir -p "$RUN_DIR/cam_diag"
ln -sfn "$RUN_DIR" "$TDIR/lap_latest"

pkill -INT -f "[t]ask1_ros.py" 2>/dev/null || true
pkill -TERM -f "[y]olo_traffic_light_node.py" 2>/dev/null || true
pkill -INT -f "[r]os2 bag record" 2>/dev/null || true
sleep 0.5

. /opt/ros/humble/setup.bash 2>/dev/null || . /opt/bros/humble/setup.bash 2>/dev/null
. "$WS/install/setup.bash" 2>/dev/null || . "$WS/install/local_setup.bash" 2>/dev/null

if ! pgrep -f "racecar_driver_node" >/dev/null || ! pgrep -f "lslidar_driver_node" >/dev/null || ! pgrep -f "publisher_imu_node" >/dev/null; then
  cd "$WS"
  ros2 launch racecar Run_car.launch.py 9>&- > "$RUN_DIR/car.log" 2>&1 &
  sleep 4
fi
pkill -9 -f "[r]f2o_laser_odometry" 2>/dev/null || true
pkill -9 -f "[m]ap_localizer.py" 2>/dev/null || true

curl -s -X POST "http://127.0.0.1:8088/api/camera?on=0&sec=600" > "$RUN_DIR/cam_off.json" || true
curl -s -X POST "http://127.0.0.1:8088/api/blackbox/start?name=task1_v7_lap&hz=20" > "$RUN_DIR/bb_start.json" || true
sleep 0.3

cd "$TDIR"
export PYTHONPATH="$TDIR:${PYTHONPATH:-}"
# Note: walk_calibration left empty after upward camera pitch adjustment so outdated
# ground.json homography cannot bias crosswalk stop distance; map geometry is used.
TASK1_VISION_DIAG_DIR="$RUN_DIR/cam_diag" python3 -u "$TDIR/yolo_traffic_light_node.py" --ros-args \
  -p light_backend:=horizontal > "$RUN_DIR/vision.log" 2>&1 &
VIS_PID=$!

ros2 bag record -o "$RUN_DIR/bag" \
  /scan /IMU_data /imu_data /tf /tf_static /localizer/tf \
  /car_cmd_vel /task1/light_frame /task1/status > "$RUN_DIR/bag.log" 2>&1 &
BAG_PID=$!

# Pre-arm safety gate: verify vision node is alive and publishing fresh /task1/light_frame
VIS_OK=0
for _ in 1 2 3 4 5 6; do
  sleep 0.5
  if ! kill -0 "$VIS_PID" 2>/dev/null; then
    echo "FATAL: yolo_traffic_light_node.py exited before arming! Check $RUN_DIR/vision.log" >&2
    cat "$RUN_DIR/vision.log" >&2 || true
    kill -INT "$BAG_PID" 2>/dev/null || true
    curl -s -X POST "http://127.0.0.1:8088/api/blackbox/stop" > "$RUN_DIR/bb_stop.json" || true
    curl -s -X POST "http://127.0.0.1:8088/api/camera?on=1" > "$RUN_DIR/cam_on.json" || true
    exit 2
  fi
  if grep -q "发布 /task1/light_frame" "$RUN_DIR/vision.log" 2>/dev/null; then
    VIS_OK=1
    break
  fi
done
if [ "$VIS_OK" -ne 1 ]; then
  if timeout 3 ros2 topic echo --once /task1/light_frame >/dev/null 2>&1; then
    VIS_OK=1
  else
    echo "FATAL: /task1/light_frame did not become ready before arming!" >&2
    cat "$RUN_DIR/vision.log" >&2 || true
    kill -TERM "$VIS_PID" 2>/dev/null || true
    kill -INT "$BAG_PID" 2>/dev/null || true
    curl -s -X POST "http://127.0.0.1:8088/api/blackbox/stop" > "$RUN_DIR/bb_stop.json" || true
    curl -s -X POST "http://127.0.0.1:8088/api/camera?on=1" > "$RUN_DIR/cam_on.json" || true
    exit 3
  fi
fi

python3 -u "$TDIR/task1_ros.py" \
  "$PLAN_FILE" \
  --field "$WS/src/racecar/map/field_20261031_1612.yaml" \
  --arm > "$RUN_DIR/race.log" 2>&1
RACE_RC=$?
echo "RACE_EXIT rc=$RACE_RC $(date -Iseconds)" > "$RUN_DIR/done.txt"

sleep 1.0
kill -INT "$BAG_PID" 2>/dev/null || true
wait "$BAG_PID" 2>/dev/null || true
curl -s -X POST "http://127.0.0.1:8088/api/blackbox/stop" > "$RUN_DIR/bb_stop.json" || true
kill -TERM "$VIS_PID" 2>/dev/null || true
wait "$VIS_PID" 2>/dev/null || true
curl -s -X POST "http://127.0.0.1:8088/api/camera?on=1" > "$RUN_DIR/cam_on.json" || true
