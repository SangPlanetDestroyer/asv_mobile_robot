#!/usr/bin/env bash
# Host driver for the simulation lab (Docker). See sim_lab/README.md.
set -euo pipefail
cd "$(dirname "$0")/.."
IMAGE=${ASV_LAB_IMAGE:-asv-lab:latest}

usage() {
    cat <<USAGE
Usage:
  sim_lab/lab.sh build                      Build the lab image (BASE_IMAGE=... to reuse a local ROS image)
  sim_lab/lab.sh run NAME [options]         Run one scenario headless, record and analyze
      --duration S      simulated seconds (default 120)
      --field left|right  which field of the arena (default left); the right one is the mirror image
      --spawn X Y YAW   start pose (default -4.47 -11.0 1.5708 on the left field, 4.47 -11.0 1.5708 on the right)
      --gates A-B       only these gates must be passed, e.g. G04-G07 (runs starting mid-course)
      --stream [PORT]   live MJPEG view of the run over HTTP (default 8081, set STREAM_BIND=127.0.0.1 to keep it local)
      --vision-params K=V,..  vision node parameters, e.g. max_ball_range_m=12
      --params K=V,..   controller ROS parameters for this run, e.g. pair_steering_gain=2.4
      --plant           open-loop plant identification (no controller), 60 s
      --urdf-sed EXPR   sed -E expression applied to the installed URDF (experiments)
      --gpu / --cpu     force NVIDIA GPU or software rendering (default: GPU when Docker has the nvidia runtime)
  sim_lab/lab.sh analyze [--gates A-B] [--mission] NAME...  Re-run the analysis on recorded runs
  sim_lab/lab.sh build-rviz                 Build the optional RViz image (asv-lab-rviz)
  sim_lab/lab.sh rviz-snapshot [OUT.png] [WAIT_S]  Run the mission with RViz under Xvfb, save a screenshot
                                            (GATES=G03,G07,G13 saves OUT-<gate>.png as each gate is passed,
                                            FIELD=right for the right field, VIEW=orbit|follow for a 3D view)
  sim_lab/lab.sh test                       Run the package unit tests in the container
  sim_lab/lab.sh gui-snapshot RUN [OUT.png] Render the monitor GUI with the photos of RUN (a mission run)
USAGE
}

image_exists() { docker image inspect "$IMAGE" >/dev/null 2>&1; }

case "${1:-}" in
build)
    docker build -t "$IMAGE" ${BASE_IMAGE:+--build-arg BASE_IMAGE="$BASE_IMAGE"} sim_lab
    ;;
build-rviz)
    image_exists || { echo "image $IMAGE missing, run: sim_lab/lab.sh build" >&2; exit 1; }
    docker build -f sim_lab/Dockerfile.rviz --build-arg BASE_IMAGE="$IMAGE" -t "${IMAGE%%:*}-rviz:latest" sim_lab
    ;;
run)
    shift
    name=${1:?run needs a NAME}; shift
    duration=120; sx=''; sy=-11.0; syaw=1.5708; field=left; gpu=(); scenario=course; use_gpu=auto; urdf_sed=''; gates=''; params=''; vparams=''; stream=''
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --duration) duration=$2; shift 2;;
            --spawn) sx=$2; sy=$3; syaw=$4; shift 4;;
            --field) field=$2; [[ $field == left || $field == right ]] || { usage; exit 1; }; shift 2;;
            --plant) scenario=plant; duration=60; shift;;
            --gates) gates=$2; shift 2;;
            --stream) stream=${2:-8081}; [[ ${2:-} =~ ^[0-9]+$ ]] && shift 2 || { stream=8081; shift; };;
            --vision-params) vparams=$2; shift 2;;
            --params) params=$2; shift 2;;
            --urdf-sed) urdf_sed=$2; shift 2;;
            --gpu) use_gpu=yes; shift;;
            --cpu) use_gpu=no; shift;;
            *) usage; exit 1;;
        esac
    done
    [[ -n $sx ]] || { [[ $field == right ]] && sx=4.47 || sx=-4.47; }
    image_exists || { echo "image $IMAGE missing, run: sim_lab/lab.sh build" >&2; exit 1; }
    if [[ $use_gpu == auto ]]; then docker info 2>/dev/null | grep -q nvidia && use_gpu=yes || use_gpu=no; fi
    [[ $use_gpu == yes ]] && gpu=(--gpus all -e NVIDIA_DRIVER_CAPABILITIES=all)
    domain=$(( (RANDOM % 100) + 1 ))
    mission=''
    # a full-course run with route guidance also has to photograph the boxes and dock
    [[ $params == *route_guidance=true* && -z $gates && $scenario == course ]] && mission=1
    publish=()
    if [[ -n $stream ]]; then
        publish=(-p "${STREAM_BIND:-0.0.0.0}:$stream:$stream")
        echo "Live view: http://<alamat-server>:$stream/   (server: $(hostname -I | tr ' ' ',' | sed 's/,$//'))"
    fi
    docker run --rm --name "asv_lab_$name" --cpus "${LAB_CPUS:-3}" --user "$(id -u):$(id -g)" "${gpu[@]}" "${publish[@]}" \
        -e HOME=/tmp/h -e GZ_IP=127.0.0.1 -e GZ_PARTITION="asv_lab_$name" -e ROS_DOMAIN_ID=$domain \
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
        -e FIELD="$field" -e MISSION="$mission" -e STREAM_PORT="$stream" -e VISION_PARAMS="$vparams" -e PARAMS="$params" -e GATES="$gates" -e URDF_SED="$urdf_sed" -e SCENARIO="$scenario" -e RUN_NAME="$name" -e DURATION="$duration" -e SPAWN_X="$sx" -e SPAWN_Y="$sy" -e SPAWN_YAW="$syaw" \
        -v "$PWD:/ws" --entrypoint bash "$IMAGE" -c "$(cat sim_lab/in_container.sh)"
    ;;
analyze)
    shift
    image_exists || { echo "image $IMAGE missing" >&2; exit 1; }
    spec=()
    while [[ ${1:-} == --gates || ${1:-} == --mission ]]; do
        if [[ $1 == --gates ]]; then spec+=(--gates "$2"); shift 2; else spec+=(--mission); shift; fi
    done
    dirs=(); for n in "$@"; do dirs+=("/ws/sim_lab/runs/$n"); done
    docker run --rm --user "$(id -u):$(id -g)" -v "$PWD:/ws" --entrypoint python3 "$IMAGE" /ws/sim_lab/analyze.py "${spec[@]}" "${dirs[@]}"
    ;;
test)
    image_exists || { echo "image $IMAGE missing" >&2; exit 1; }
    docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp/h -v "$PWD:/ws" -w /ws/ros2_ws/src/my_robot --entrypoint bash "$IMAGE" \
        -c 'source /opt/ros/jazzy/setup.bash && PYTHONPATH=.:$PYTHONPATH python3 -m unittest discover -s test -p "test_*.py"'
    ;;
rviz-snapshot)
    rimage="${IMAGE%%:*}-rviz:latest"
    docker image inspect "$rimage" >/dev/null 2>&1 || { echo "image $rimage missing, run: sim_lab/lab.sh build-rviz" >&2; exit 1; }
    out=${2:-sim_lab/runs/rviz.png}; wait_s=${3:-190}
    mkdir -p "$(dirname "$out")"
    docker run --rm --name "asv_lab_rviz_$RANDOM" --cpus 6 --user "$(id -u):$(id -g)" --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
        -e HOME=/tmp/h -e GZ_IP=127.0.0.1 -e GZ_PARTITION=asv_lab_rviz -e ROS_DOMAIN_ID=$(( (RANDOM % 100) + 101 )) \
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -e OUT="/ws/$out" -e WAIT="$wait_s" -e GATES="${GATES:-}" -e FIELD="${FIELD:-left}" -e VIEW="${VIEW:-top}" \
        -v "$PWD:/ws" --entrypoint bash "$rimage" /ws/sim_lab/in_container_rviz.sh
    ;;
gui-snapshot)
    image_exists || { echo "image $IMAGE missing" >&2; exit 1; }
    run=${2:?gui-snapshot needs a RUN name}; out=${3:-sim_lab/runs/$run/gui.png}
    [[ -f sim_lab/runs/$run/photos/index.jsonl ]] || { echo "no photos in sim_lab/runs/$run" >&2; exit 1; }
    docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp/h -e ROS_DOMAIN_ID=$(( (RANDOM % 100) + 101 )) \
        -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST -v "$PWD:/ws" --entrypoint bash "$IMAGE" -c "
        source /opt/ros/jazzy/setup.bash
        export PYTHONPATH=/ws/ros2_ws/src/my_robot:\$PYTHONPATH DISPLAY=:77
        Xvfb :77 -screen 0 1000x1100x24 >/dev/null 2>&1 &
        sleep 1
        python3 /ws/sim_lab/gui_snapshot.py publisher /ws/sim_lab/runs/$run 14 &
        publisher=\$!
        sleep 3
        python3 /ws/sim_lab/gui_snapshot.py capture /ws/$out 7
        kill \$publisher 2>/dev/null; kill %1 2>/dev/null; true" 
    ;;
*)
    usage; exit 1;;
esac
