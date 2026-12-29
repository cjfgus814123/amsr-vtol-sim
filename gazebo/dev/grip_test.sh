#!/bin/bash
# PX4 1.17.0 + Gazebo + MAVROS + 카메라 + YOLO + krac24 미션을 한 번에 실행한다.
# 미션 코드는 이 저장소의 ros2_ws, PX4는 ~/PX4-1.17.0을 쓴다. 끝낼 때는 Ctrl+C.
usage() { cat <<'U'
사용법: ./run_mission.sh [옵션]
  --auto-grip    구조 지점 착지 뒤 파지와 재이륙까지 자동 (없으면 직접 명령)
  --no-start     미션 업로드까지만 하고, 이륙은 QGC에서 직접
  --no-lift      새 천이 코드 끄기 (VT_F_LIFT_BLND=0)
  --box-at-wp    상자를 구조 WP(6번) 바로 아래에 놓기 (없으면 auto_spawn2.sh 좌표)
  --orig         모델·설정·추적기를 고치지 않고 원본 그대로 사용 (비교용, 천이 안 됨)
  --headless     Gazebo 창 없이 실행
  --instance N   0이 아니면 기존 시뮬과 분리해서 실행 (시험용, QGC에 안 보임)
U
}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
PX4=${PX4_DIR:-$HOME/PX4-1.17.0}; WS=${ROS2_WS:-$(cd "$HERE/.." && pwd)/ros2_ws}
PLAN=${PLAN:-$WS/src/krac_control/src/krac24.plan}
N=0; LIFT=4; HEAD=; ORIG=; BOXWP=; ARGS=()
while [ $# -gt 0 ]; do case $1 in
  --auto-grip|--no-start) ARGS+=("$1");;
  --no-lift) LIFT=0;;
  --headless) HEAD=1;;
  --box-at-wp) BOXWP=1;;
  --orig) ORIG=1;;
  --instance) shift; N=$1; [[ $N =~ ^[0-9]$ ]] || { echo "인스턴스 번호는 0~9입니다."; exit 1; };;
  -h|--help) usage; exit 0;;
  *) echo "모르는 옵션: $1"; usage; exit 1;;
esac; shift; done
for f in "$PX4/build/px4_sitl_default/bin/px4" "$PLAN" "$WS/install/setup.bash"; do
  [ -e "$f" ] || { echo "파일이 없습니다: $f"; exit 1; }; done

if [ "$N" = 0 ]; then
  if pgrep -x px4 >/dev/null || pgrep -f '^gz sim' >/dev/null || pgrep -x mavros_node >/dev/null; then
    echo "이미 켜진 PX4, Gazebo 또는 MAVROS가 있습니다. 먼저 그 터미널에서 Ctrl+C로 끈 뒤 다시 실행하세요."
    pgrep -ax px4; pgrep -af '^gz sim'; pgrep -ax mavros_node; exit 1
  fi
  make -C "$PX4" px4_sitl_default || exit 1    # 고친 코드가 있으면 다시 빌드
else
  export GZ_PARTITION=amsr$N ROS_DOMAIN_ID=$((80+N)) ROS_LOCALHOST_ONLY=1
fi

"$HERE/make_models.sh" || exit 1
L=$HERE/logs/$(date +%m%d_%H%M%S)_$N; mkdir -p "$L/px4"; cd "$L/px4" || exit 1
B=$PX4/build/px4_sitl_default; cp "$B/rootfs/gz_env.sh" .
cp -r "$B/etc" etc_run; ETC=$PWD/etc_run; AF=etc_run/init.d-posix/airframes/1984_gz_amsr_vtol    # 설정 사본 (원본은 그대로)
if [ "$N" != 0 ]; then    # 분리 실행: QGC 포트로 보내지 않는다
  sed -i 's/^\(mavlink start -x -u $udp_gcs_port_local\) -r/\1 -o 14999 -r/' etc_run/init.d-posix/px4-rc.mavlink
fi
# QGC가 없으면 GCS 연결 검사 때문에 시동이 안 걸리므로 그때만 끈다
if [ "$N" != 0 ] || ! pgrep -f QGroundControl >/dev/null; then sed -i 's/NAV_DLL_ACT 2/NAV_DLL_ACT 0/' $AF; echo "QGC 없음: GCS 끊김 검사(NAV_DLL_ACT)를 끕니다"; fi
if [ -z "$ORIG" ]; then
  # 0이 아니면 PX4가 푸셔 추력을 모터 5개 평균으로 나눠, 명령의 5배가 푸셔에 나간다
  sed -i 's/CA_ROTOR4_PZ 0.002/CA_ROTOR4_PZ 0.0/' $AF
  # 푸셔 방향·추력과 속도 센서를 고친 모델 사본
  mkdir -p "$L/models/amsr_vtol"
  python3 "$HERE/fix_model.py" "$HERE/../px4/models/amsr_vtol/model.sdf" "$L/models/amsr_vtol/model.sdf" || { echo "모델 사본 만들기 실패"; exit 1; }
  echo "export PX4_GZ_MODELS=$L/models" >> gz_env.sh
fi

PIDS=()
start() { local n=$1; shift; echo "  시작: $n"; setsid "$@" >"$L/$n.log" 2>&1 </dev/null & PIDS+=($!); }
cleanup() { trap - EXIT INT TERM; echo; echo "이 스크립트가 띄운 것만 끕니다..."
  for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null; done; sleep 3
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done; echo "로그: $L"; }
trap cleanup EXIT; trap 'exit 130' INT TERM
die() { echo "실패: $1"; exit 1; }

echo "[1] PX4 + Gazebo (천이 추력 유지 VT_F_LIFT_BLND=$LIFT)"
unset GZ_SIM_RESOURCE_PATH PX4_GZ_WORLD
start px4 env GZ_IP=127.0.0.1 ${HEAD:+HEADLESS=1} PX4_SIM_MODEL=gz_amsr_vtol PX4_PARAM_VT_F_LIFT_BLND=$LIFT "$B/bin/px4" -i "$N" -d "$ETC"
for i in $(seq 90); do grep -q 'Startup script returned successfully' "$L/px4.log" && break; kill -0 "${PIDS[0]}" 2>/dev/null || die "PX4가 꺼졌습니다. $L/px4.log"; sleep 1; done
grep -q 'Startup script returned successfully' "$L/px4.log" || die "PX4 시작 시간 초과. $L/px4.log"

set +u; source /opt/ros/humble/setup.bash; source "$WS/install/setup.bash"
export YOLO_CONFIG_DIR=$HERE/.ultralytics PYTHONUNBUFFERED=1 RCUTILS_LOGGING_BUFFERED_STREAM=0; mkdir -p "$YOLO_CONFIG_DIR"
M=amsr_vtol_$N; CAM=/world/default/model/$M/link/camera_link/sensor/imager/image

echo "[2] ROS 2 노드"
start mavros ros2 launch mavros px4.launch fcu_url:=udp://127.0.0.1:$((14540+N))@$((14580+N)) tgt_system:=$((N+1)) namespace:=mavros
start camera ros2 run ros_gz_image image_bridge "$CAM" --ros-args -r "$CAM:=/camera/image_raw"
start servo ros2 run ros_gz_bridge parameter_bridge "/model/$M/servo_4@std_msgs/msg/Float64]gz.msgs.Double" "/model/$M/servo_5@std_msgs/msg/Float64]gz.msgs.Double" "/model/$M/servo_6@std_msgs/msg/Float64]gz.msgs.Double"
python3 -c pass
export PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python
python3 "$HERE/dev/grip_test.py" --model "$M" --log "$L" --box "${BOX:-$HERE/models/box/model.sdf}" --angle "${ANGLE:-0}" --close "${CLOSE:-0.5}" --dx "${DX:-0}" --dy "${DY:-0}"
