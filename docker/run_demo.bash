#!/bin/bash
# Headless FAST-Dynamic-Vision demo: replays the authors' bags through the
# event detector (+ the ceres trajectory estimator on the mocap bags), records
# the outputs and evaluates them with docker/evaluate.py.
set -u
DATA=${DEMO_DATA:-/data}
RATE=${DEMO_RATE:-0.5}
BAGS=${DEMO_BAGS:-"traj_est/mocap_traj_est_demo_01.bag traj_est/mocap_traj_est_demo_03.bag event_detector/test_vins.bag"}
OUT=${DEMO_OUT:-$(mktemp -d)}
mkdir -p "$OUT"

# shellcheck disable=SC1091
source /ws/devel/setup.bash
export ROS_LOG_DIR="$OUT/roslog"

cleanup() {
    for p in ${REC:-} ${LAUNCH:-} ${CORE:-}; do kill -INT "$p" 2>/dev/null; done
    sleep 2
    for p in ${REC:-} ${LAUNCH:-} ${CORE:-}; do kill -9 "$p" 2>/dev/null; done
}
trap cleanup EXIT

missing=0
for b in $BAGS; do
    if [ ! -f "$DATA/$b" ]; then echo "[demo] missing bag $DATA/$b (mount the dataset branch at $DATA)"; missing=1; fi
done
if [ "$missing" = 1 ]; then echo "[demo] RESULT: FAIL"; exit 1; fi

roscore -p "${ROS_PORT:-11311}" > "$OUT/roscore.log" 2>&1 &
CORE=$!
for _ in $(seq 1 30); do rosparam list >/dev/null 2>&1 && break; sleep 1; done
rosparam set use_sim_time true

results=()
for b in $BAGS; do
    name=$(basename "$b" .bag)
    case "$b" in
        traj_est/*)       launch="bullet_traj_est traj_estimate.launch" ;;
        event_detector/*) launch="detector detection_vins.launch" ;;
        *)                launch="bullet_traj_est traj_estimate.launch" ;;
    esac
    echo "[demo] === $b  ($launch, rate $RATE) ==="
    # shellcheck disable=SC2086
    roslaunch $launch > "$OUT/$name.launch.log" 2>&1 &
    LAUNCH=$!
    sleep 5
    rosbag record -O "$OUT/$name.out.bag" /cam_bullet_point /cam_depth_bullet_point \
        /planning/trajectory /vicon/ball/ball \
        > "$OUT/$name.record.log" 2>&1 &
    REC=$!
    sleep 3
    rosbag play -q --clock -r "$RATE" "$DATA/$b"
    sleep 3
    kill -INT "$REC"; wait "$REC" 2>/dev/null
    kill -INT "$LAUNCH"; wait "$LAUNCH" 2>/dev/null
    REC=""; LAUNCH=""
    python3 /ws/docker/evaluate.py "$OUT/$name.out.bag"
    results+=("$?")
done

echo "[demo] outputs in $OUT"
for r in "${results[@]}"; do
    if [ "$r" != 0 ]; then echo "[demo] RESULT: FAIL"; exit 1; fi
done
echo "[demo] RESULT: PASS"
