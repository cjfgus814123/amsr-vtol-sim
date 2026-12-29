#!/usr/bin/env bash
# Gazebo 시뮬 설치: PX4 1.17.0(우리 기체, 천이 코드)을 받아 빌드하고, 이 저장소의 미션 코드(ros2_ws)를 빌드한다.
# 이미 있는 PX4 폴더의 코드는 바꾸지 않는다. 끊기거나 코드를 고친 뒤에 다시 실행해도 된다.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"; HERE=$PWD
PX4=${PX4_DIR:-$HOME/PX4-1.17.0}
unset PYTHONPATH
[ -f /opt/ros/humble/setup.bash ] || { echo "ROS 2 Humble이 없습니다. README의 준비 항목을 먼저 하세요."; exit 1; }

echo "[1/4] PX4 1.17.0: $PX4"
SUM=$(cat px4/*.patch | sha256sum)
if [ -e "$PX4/.amsr_patched" ]; then
  [ "$(cat "$PX4/.amsr_patched")" = "$SUM" ] || { echo "저장소의 PX4 패치가 설치한 것과 다릅니다. PX4를 직접 고쳤다면 px4/save.sh로 저장하고, 아니면 $PX4 폴더의 이름을 바꾼 뒤 다시 실행하세요."; exit 1; }
elif [ -e "$PX4" ] && [ ! -e "$PX4/.amsr_setup" ]; then
  grep -q VT_F_LIFT_BLND "$PX4/src/modules/vtol_att_control/standard_params.c" 2>/dev/null && [ -e "$PX4/ROMFS/px4fmu_common/init.d-posix/airframes/1984_gz_amsr_vtol" ] ||
    { echo "우리 기체가 없는 PX4 폴더라 쓸 수 없습니다: $PX4 (다른 위치를 쓰려면 PX4_DIR=경로)"; exit 1; }
  echo "  이미 있는 폴더를 그대로 씁니다"
else
  rm -rf "$PX4"; mkdir -p "$PX4"; touch "$PX4/.amsr_setup"    # 이 스크립트가 만들다 만 폴더만 지운다
  git -C "$PX4" init -q; git -C "$PX4" remote add origin https://github.com/PX4/PX4-Autopilot.git
  git -C "$PX4" fetch -q --depth 1 origin tag v1.17.0; git -C "$PX4" -c advice.detachedHead=false checkout -q v1.17.0
  git -C "$PX4" submodule update -q --init --recursive --depth 1 --jobs 4
  G=$PX4/Tools/simulation/gz
  cp -r px4/models/amsr_vtol "$G/models/"
  git -C "$G" apply --whitespace=nowarn "$HERE/px4/gz_models.patch"
  git -C "$PX4" apply --whitespace=nowarn "$HERE/px4/px4_v1.17.0.patch"
  echo "$SUM" > "$PX4/.amsr_patched"
fi
make -C "$PX4" px4_sitl_default

echo "[2/4] 미션 코드: ros2_ws"
source /opt/ros/humble/setup.bash
(cd ros2_ws && colcon build --symlink-install)

echo "[3/4] 상자와 마커 모델"
gazebo/make_models.sh

echo "[4/4] 파이썬 패키지 확인"
PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python python3 -c 'import cv2, numpy, torch, ultralytics; cv2.aruco; from gz.transport13 import Node; from gz.msgs10 import pose_v_pb2' || { echo "위의 빠진 패키지를 README의 준비 항목대로 설치하세요."; exit 1; }
echo; echo "설치 완료. 다음: gazebo/run_mission.sh --auto-grip"
