#!/usr/bin/env bash
# Runs inside the lab container: build, launch the simulation, record, analyze.
# Environment: RUN_NAME DURATION SPAWN_X SPAWN_Y SPAWN_YAW [FIELD=left|right]
set -o pipefail
source /opt/ros/jazzy/setup.bash
set -u
cd /ws/ros2_ws
colcon build --packages-select my_robot --build-base /tmp/build --install-base /tmp/install >/tmp/build.log 2>&1 \
    || { tail -30 /tmp/build.log; exit 2; }
set +u
source /tmp/install/setup.bash
set -u
export GZ_SIM_RESOURCE_PATH=/ws
export ASV_FIELD=${FIELD:-left}
# Optional experiment hook: sed expressions applied to the installed URDF only (repo stays untouched).
if [ -n "${URDF_SED:-}" ]; then
    URDF=$(find /tmp/install -name robot.urdf | head -1)
    [ -n "$URDF" ] || { echo "installed URDF not found" >&2; exit 4; }
    cp "$URDF" /tmp/robot.urdf.orig
    sed -i -E "${URDF_SED}" "$URDF"
    cmp -s "$URDF" /tmp/robot.urdf.orig && { echo "URDF_SED changed nothing" >&2; exit 4; }
    diff /tmp/robot.urdf.orig "$URDF" > "/ws/sim_lab/runs/${RUN_NAME}.urdf.diff" || true
fi

OUT=/ws/sim_lab/runs/${RUN_NAME}
mkdir -p "$OUT"
CONTROLLER_PARAMS=""
if [ -n "${PARAMS:-}" ]; then
    python3 - <<PY
import sys
pairs = [item.split("=", 1) for item in """${PARAMS}""".split(",") if item]
import re
def typed(k, v):  # integer-looking values must be doubles, ROS rejects int overrides of double parameters
    return v if k == "expected_gate_count" or not re.fullmatch(r"-?\d+", v) else v + ".0"
lines = ["asv_mission_controller:", "  ros__parameters:"] + [f"    {k}: {typed(k, v)}" for k, v in pairs]
open("/tmp/controller_params.yaml", "w").write("\n".join(lines) + "\n")
PY
    cp /tmp/controller_params.yaml "$OUT/controller_params.yaml"
    CONTROLLER_PARAMS=/tmp/controller_params.yaml
fi
VISION_PARAMS_FILE=""
VISION_PARAMS="${VISION_PARAMS:+$VISION_PARAMS,}photo_dir=/ws/sim_lab/runs/${RUN_NAME}/photos"
if [ -n "${VISION_PARAMS:-}" ]; then
    python3 - <<PY
pairs = [item.split("=", 1) for item in """${VISION_PARAMS}""".split(",") if item]
import re
lines = ["asv_vision:", "  ros__parameters:"] + [
    f"    {k}: {v + '.0' if re.fullmatch(r'-?\\d+', v) else v}" for k, v in pairs
]
open("/tmp/vision_params.yaml", "w").write("\n".join(lines) + "\n")
PY
    cp /tmp/vision_params.yaml "$OUT/vision_params.yaml"
    VISION_PARAMS_FILE=/tmp/vision_params.yaml
fi
CONTROLLER=true
[ "${SCENARIO:-course}" = "plant" ] && CONTROLLER=false
ros2 launch my_robot asv_gazebo.launch.py field:=${ASV_FIELD} spawn_x:=${SPAWN_X} spawn_y:=${SPAWN_Y} spawn_yaw:=${SPAWN_YAW} \
    enable_mission_controller:=${CONTROLLER} ${CONTROLLER_PARAMS:+controller_params:=$CONTROLLER_PARAMS} ${VISION_PARAMS_FILE:+vision_params:=$VISION_PARAMS_FILE} >"$OUT/launch.log" 2>&1 &
LAUNCH_PID=$!

READY=0
for _ in $(seq 1 180); do
    kill -0 $LAUNCH_PID 2>/dev/null || { echo "launch exited early, see $OUT/launch.log" >&2; exit 3; }
    if ros2 topic list 2>/dev/null | grep -q /top_camera/image_raw && gz topic -l 2>/dev/null | grep -q dynamic_pose; then READY=1; break; fi
    sleep 1
done
[ $READY = 1 ] || { echo "simulation never became ready" >&2; exit 3; }

if [ "${SCENARIO:-course}" = "plant" ]; then
    python3 /ws/sim_lab/plant_test.py >"$OUT/plant_test.log" 2>&1 &
    python3 /ws/sim_lab/recorder.py --out "$OUT" --duration "${DURATION}" >"$OUT/recorder.log" 2>&1
else
    python3 /ws/sim_lab/recorder.py --out "$OUT" --duration "${DURATION}" --stop-on-finish ${STREAM_PORT:+--stream-port "$STREAM_PORT"} \
        >"$OUT/recorder.log" 2>&1
fi
kill -INT $LAUNCH_PID 2>/dev/null; sleep 2; kill -9 $LAUNCH_PID 2>/dev/null
pkill -9 -f "gz sim" 2>/dev/null
if [ "${SCENARIO:-course}" = "plant" ]; then
    python3 /ws/sim_lab/plant_analyze.py "$OUT" | tee "$OUT/plant_report.txt"
else
    python3 /ws/sim_lab/analyze.py ${GATES:+--gates "$GATES"} ${MISSION:+--mission} "$OUT"
fi
