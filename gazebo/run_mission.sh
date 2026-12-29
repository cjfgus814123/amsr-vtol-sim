#!/bin/bash
# PX4 1.17.0 + Gazebo + MAVROS + 카메라 + YOLO + krac24 미션을 한 번에 실행한다.
# 미션 코드는 이 저장소의 ros2_ws, PX4는 ~/PX4-1.17.0을 쓴다. 끝낼 때는 Ctrl+C.
usage() { cat <<'U'
사용법: ./run_mission.sh [옵션]
  --craft 이름   mod(기본) 확대 조종면+모터 5도, now 지금 기체: JSBSim과 같은 숫자와 파라미터
                 prev 예전 모델 (날개 면적이 실제의 2.4배, 비교용)
  --auto-grip    구조 지점 착지 뒤 파지와 재이륙까지 자동 (없으면 직접 명령)
  --no-start     미션 업로드까지만 하고, 이륙은 QGC에서 직접
  --no-lift      새 천이 코드 끄기 (VT_F_LIFT_BLND=0)
  --box-at-wp    상자를 구조 WP(6번) 바로 아래에 놓기 (없으면 auto_spawn2.sh 좌표)
  --weights 파일 YOLO 가중치 (기본값: weights/box_sim.pt가 있으면 그것, 없으면 기존 best.pt)
  --box 동,북,각도   상자 위치(m)와 방향(도)을 직접 지정
  --lander-orig  착륙 노드와 미션 FSM을 고치지 않은 원본으로 (비교용)
  --orig         모델·설정·추적기를 고치지 않고 원본 그대로 사용 (비교용, 천이 안 됨)
  --headless     Gazebo 창과 카메라 창 없이 실행
  --no-camera    카메라 창만 띄우지 않기 (기본은 비전 인식 결과가 겹친 카메라 화면을 자동으로 띄움)
  --instance N   0이 아니면 기존 시뮬과 분리해서 실행 (시험용, QGC에 안 보임)
U
}
HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
PX4=${PX4_DIR:-$HOME/PX4-1.17.0}; WS=${ROS2_WS:-$(cd "$HERE/.." && pwd)/ros2_ws}
PLAN=${PLAN:-$WS/src/krac_control/src/krac24.plan}
N=0; VIEW=1; LIFT=; CRAFT=; HEAD=; ORIG=; BOXWP=; BOX=; LORIG=; W=$HERE/weights/box_sim.pt; ARGS=()
[ -e "$W" ] || W=$WS/src/krac_vision/weights/best.pt
while [ $# -gt 0 ]; do case $1 in
  --auto-grip|--no-start) ARGS+=("$1");;
  --no-lift) LIFT=0;;
  --craft) shift; CRAFT=$1; [[ $CRAFT =~ ^(mod|now|prev)$ ]] || { echo "--craft 는 mod, now, prev 중 하나입니다."; exit 1; };;
  --headless) HEAD=1; VIEW=;;
  --no-camera) VIEW=;;
  --box-at-wp) BOXWP=1;;
  --orig) ORIG=1; LORIG=1;;
  --lander-orig) LORIG=1;;
  --weights) shift; W=$(realpath "$1");;
  --box) shift; BOX=$1; [[ $BOX =~ ^-?[0-9.]+,-?[0-9.]+(,-?[0-9.]+)?$ ]] || { echo "상자 위치는 동,북,각도로 적습니다."; exit 1; };;
  --instance) shift; N=$1; [[ $N =~ ^[0-9]$ ]] || { echo "인스턴스 번호는 0~9입니다."; exit 1; };;
  -h|--help) usage; exit 0;;
  *) echo "모르는 옵션: $1"; usage; exit 1;;
esac; shift; done
[ -z "$CRAFT" ] || [ -z "$ORIG" ] || { echo "--craft 와 --orig 는 함께 쓸 수 없습니다."; exit 1; }
[ -n "$CRAFT" ] || [ -n "$ORIG" ] || CRAFT=mod
[ "$CRAFT" != prev ] || CRAFT=    # 아래에서 빈 값은 예전 모델
[ -n "$LIFT" ] || { LIFT=4; [ "$CRAFT" != now ] || LIFT=0; }    # now 기체에서는 새 천이 코드가 JSBSim에서 7.8 m 떠올랐다
for f in "$PX4/build/px4_sitl_default/bin/px4" "$PLAN" "$WS/install/setup.bash" "$W"; do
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
  python3 "$HERE/fix_model.py" "$HERE/../px4/models/amsr_vtol/model.sdf" "$L/models/amsr_vtol/model.sdf" $CRAFT || { echo "모델 사본 만들기 실패"; exit 1; }
  # JSBSim에서 쓴 PX4 파라미터를 기체 설정 뒤에 덮어쓴다
  [ -z "$CRAFT" ] || python3 -c "import json,sys; print(*(f'param set {k} {v}' for k,v in json.load(open(sys.argv[1]))[sys.argv[2]]['params'].items()), sep='\n')" "$HERE/craft.json" "$CRAFT" > "$AF.post" || { echo "파라미터 만들기 실패"; exit 1; }
  echo "export PX4_GZ_MODELS=$L/models" >> gz_env.sh
fi

PIDS=()
start() { local n=$1; shift; echo "  시작: $n"; setsid "$@" >"$L/$n.log" 2>&1 </dev/null & PIDS+=($!); }
cleanup() { trap - EXIT INT TERM; echo; echo "이 스크립트가 띄운 것만 끕니다..."
  for p in "${PIDS[@]}"; do kill -TERM -- "-$p" 2>/dev/null; done; sleep 3
  for p in "${PIDS[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done; echo "로그: $L"; }
trap cleanup EXIT; trap 'exit 130' INT TERM
die() { echo "실패: $1"; exit 1; }

# 출발 위치: 환경변수(~/.bashrc)가 없으면 미션 파일의 계획 홈을 쓴다
if [ -z "$PX4_HOME_LAT" ] || [ -z "$PX4_HOME_LON" ] || [ -z "$PX4_HOME_ALT" ]; then
  read -r PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT < <(python3 -c "import json,sys; print(*json.load(open(sys.argv[1]))['mission']['plannedHomePosition'])" "$PLAN")
  export PX4_HOME_LAT PX4_HOME_LON PX4_HOME_ALT
fi
echo "출발 위치: $PX4_HOME_LAT, $PX4_HOME_LON"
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
TRACK=$WS/src/krac_vision/krac_vision/vision_tracker.py
if [ -z "$ORIG" ]; then    # 홈 마커는 4x4 규격(23번)인데 원본은 5x5를 찾는다. 규격과 상자 각도를 고친 사본을 쓴다
  echo "  YOLO 가중치: $W"
  python3 "$HERE/fix_tracker.py" "$TRACK" "$L/vision_tracker.py" "$W" || die "추적기 사본 만들기"; TRACK=$L/vision_tracker.py
fi
start vision python3 "$TRACK"
[ -z "$VIEW" ] || start camera_view python3 "$HERE/camera_view.py"    # 십자선, 검출 상자, 고도가 겹친 카메라 창
if [ -n "$LORIG" ]; then start lander ros2 run krac_control precision_lander; else
  # 카메라 상수와 집게 간격을 모델에 맞춘 수정본 (lander/precision_lander.cpp)
  LB=$HERE/lander/build; cmake -S "$HERE/lander" -B "$LB" -DCMAKE_BUILD_TYPE=Release >"$L/lander_build.log" 2>&1 && make -C "$LB" >>"$L/lander_build.log" 2>&1 || die "착륙 노드 빌드. $L/lander_build.log"
  start lander "$LB/precision_lander"
fi
if [ -n "$LORIG" ]; then start fsm ros2 run krac_control vtol_fsm; else start fsm "$LB/vtol_fsm"; fi    # 착지 감지를 고친 사본

echo "[3] 마커와 상자 놓기"
spawn() { gz service -s /world/default/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 5000 \
  --req "sdf_filename: \"file://${MD:-$HERE/fuel_models}/$1/model.sdf\" name: \"$2\" pose: {position: {x: $3, y: $4, z: $5} orientation: {z: ${6:-0}, w: ${7:-1}}}" | grep -q true || die "$2 놓기"; }
# krac24의 auto_spawn2.sh와 같은 좌표. 단, 홈 마커 높이는 0.1이 아니라 0으로 둔다.
# 0.1이면 판이 서 있는 기체의 착륙 다리 위쪽을 가로질러 기체가 뜨지 못한다
BX=-22.48; BY=-31.59
[ -n "$BOXWP" ] && read -r BX BY < <(python3 - "$PLAN" <<'P'
import json, math, sys
m = json.load(open(sys.argv[1]))['mission']; a, o = m['plannedHomePosition'][:2]; p = m['items'][6]['params']
print(round((p[5]-o)*111319.5*math.cos(math.radians(a)), 2), round((p[4]-a)*110940, 2))
P
)
Q="0 1"; [ -n "$BOX" ] && { IFS=, read -r BX BY A <<<"$BOX"; Q=$(python3 -c "import math; a=math.radians(${A:-0})/2; print(math.sin(a), math.cos(a))"); }
echo "  상자 위치: 동 $BX m, 북 $BY m"
# 원본 상자는 무게중심이 모서리에 있고 0.1 m에서 떨어뜨리면 가끔 옆으로 넘어진다. 무게중심을 가운데로 옮긴 사본을 바닥에 놓는다
BZ=0.1; BM=; [ -z "$ORIG" ] && { BZ=0.007; BM=$HERE/models; }
spawn v_marker v_marker 0 0 0; MD=$BM spawn box rescue_box "$BX" "$BY" $BZ $Q; spawn land_marker rescue_background "$BX" "$BY" 0

echo "[4] 미션 업로드: $PLAN"
timeout 90 python3 "$WS/src/krac_mission/src/mission_loader.py" --ros-args -p plan_file:="$PLAN" 2>&1 | tee "$L/upload.log"
grep -q 'push SUCCESS' "$L/upload.log" || die "미션 업로드. $L/mavros.log"

if [ -z "$ORIG" ]; then
  # precision_lander는 기체 기준(앞/왼쪽) 속도를 낸다. MAVROS 기본값은 동/북 기준이라 마커 둘레를 빙빙 돈다
  ros2 param set /mavros/setpoint_velocity mav_frame BODY_NED | tee "$L/mav_frame.log"; grep -q successful "$L/mav_frame.log" || die "MAVROS 속도 기준 설정"
fi

sleep 2; ! grep -q 'far away from home' "$L/px4.log" || die "출발 위치가 미션 장소에서 멉니다. PX4_HOME_LAT/LON과 미션 파일을 확인하세요."

echo "[5] 확인과 비행"
PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python python3 "$HERE/flight.py" --model "$M" --plan "$PLAN" --log "$L" "${ARGS[@]}"; R=$?
[ -z "$HEAD" ] && [ $R = 0 ] && { echo "시뮬은 켜 두었습니다. 끝내려면 Ctrl+C"; while kill -0 "${PIDS[0]}" 2>/dev/null; do sleep 1; done; }
exit $R
