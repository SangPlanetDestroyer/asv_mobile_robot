#!/usr/bin/env bash
# Inside the asv-lab-rviz container: run the mission simulation, the RViz publisher and RViz under
# Xvfb (software OpenGL), then save a screenshot. Environment: OUT (png path), WAIT (wall seconds).
# With GATES (e.g. "G03,G07,G10,G13") it instead saves OUT-<gate>.png as the controller logs each gate
# (past Gxx for G01-G10, the final position for G13) and stops after the last one.
set -o pipefail
source /opt/ros/jazzy/setup.bash
cd /ws/ros2_ws
colcon build --packages-select my_robot --build-base /tmp/build --install-base /tmp/install >/tmp/build.log 2>&1 \
    || { tail -30 /tmp/build.log; exit 2; }
set +u
source /tmp/install/setup.bash
export GZ_SIM_RESOURCE_PATH=/ws
FIELD=${FIELD:-left}
if [[ $FIELD == right ]]; then SPAWN_POSE='[4.47,-11.0,1.5708]'; else SPAWN_POSE='[-4.47,-11.0,1.5708]'; fi

cat >/tmp/controller_params.yaml <<'PARAMS'
asv_mission_controller:
  ros__parameters:
    route_guidance: true
PARAMS

RVIZ_CONFIG=/tmp/asv_run.rviz
PYTHONPATH=/ws/ros2_ws/src/my_robot python3 - <<PY
from asv_rviz_config import prepare_config
text = open("/tmp/install/my_robot/share/my_robot/rviz/asv.rviz").read()
open("$RVIZ_CONFIG", "w").write(prepare_config(text, "$FIELD", "${VIEW:-top}"))
PY
Xvfb :79 -screen 0 1600x1000x24 +extension GLX >/dev/null 2>&1 &
sleep 1
ros2 launch my_robot asv_gazebo.launch.py field:=$FIELD controller_params:=/tmp/controller_params.yaml >/tmp/launch.log 2>&1 &
LAUNCH=$!
ros2 run my_robot asv_rviz_publisher --ros-args -p use_sim_time:=true -p field:=$FIELD -p "spawn_pose:=$SPAWN_POSE" >/tmp/rviz_publisher.log 2>&1 &
sleep 20
DISPLAY=:79 LIBGL_ALWAYS_SOFTWARE=1 QT_QPA_PLATFORM=xcb \
    ros2 run rviz2 rviz2 -d "$RVIZ_CONFIG" --ros-args -p use_sim_time:=true \
    >/tmp/rviz.log 2>&1 &
grab() {
    DISPLAY=:79 python3 -c "from PIL import ImageGrab; ImageGrab.grab(xdisplay=':79').save('$1'); print('saved $1')"
}
if [[ -n "${GATES:-}" ]]; then
    base=${OUT%.png}
    deadline=$((SECONDS + ${WAIT:-400}))
    for gate in ${GATES//,/ }; do
        if [[ $gate == G13 ]]; then pattern="G13: posisi akhir tercapai"; else pattern="Route guidance: past $gate,"; fi
        until grep -q "$pattern" /tmp/launch.log; do
            (( SECONDS < deadline )) || { echo "timeout waiting for $gate"; break 2; }
            sleep 0.5
        done
        sleep 1.5
        grab "${base}-${gate}.png"
    done
    cp /tmp/launch.log "${base}.launch.log"
    kill -INT $LAUNCH 2>/dev/null; sleep 2; pkill -9 -f "gz sim" 2>/dev/null; pkill -9 -f rviz2 2>/dev/null
    exit 0
fi
sleep "${WAIT:-150}"
DISPLAY=:79 python3 - <<PY
from PIL import ImageGrab
ImageGrab.grab(xdisplay=":79").save("${OUT}")
print("saved ${OUT}")
PY
cp /tmp/rviz.log "${OUT%.png}.rviz.log"; cp /tmp/rviz_publisher.log "${OUT%.png}.publisher.log"; cp /tmp/launch.log "${OUT%.png}.launch.log"
kill -INT $LAUNCH 2>/dev/null; sleep 2; pkill -9 -f "gz sim" 2>/dev/null; pkill -9 -f rviz2 2>/dev/null; true
