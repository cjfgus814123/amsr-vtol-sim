#!/usr/bin/env bash
# Gazebo 시뮬 설치: PX4 1.17.0(우리 기체, 천이 코드) + krac24 미션 코드 + 상자·마커 모델
# 이미 있는 폴더와 모델은 덮어쓰지 않는다. 끊기면 다시 실행하면 이어서 한다.
set -eo pipefail
cd "$(dirname "$(readlink -f "$0")")"; HERE=$PWD
PX4=${PX4_DIR:-$HOME/PX4-1.17.0}; WS=${ROS2_WS:-$HOME/ros2_ws}
MODEL_REPO=https://github.com/cjfgus814123/PX4-Autopilot.git; MODEL_REV=be5652341382c9573c9b4bbcf07a6ed88115e0f2
KRAC_REPO=https://github.com/cjfgus814123/krac24.git; KRAC_REV=e71e4c4bca9dd98ddc5fec8ab0f62abfd07bae78
unset PYTHONPATH
[ -f /opt/ros/humble/setup.bash ] || { echo "ROS 2 Humble이 없습니다. README의 준비 항목을 먼저 하세요."; exit 1; }

echo "[1/4] PX4 1.17.0: $PX4"
if [ ! -e "$PX4/.amsr_patched" ]; then
  if [ -e "$PX4" ] && [ ! -e "$PX4/.amsr_setup" ]; then echo "이미 있는 폴더라 건드리지 않습니다: $PX4 (다른 위치를 쓰려면 PX4_DIR=경로)"; exit 1; fi
  rm -rf "$PX4"; mkdir -p "$PX4"; touch "$PX4/.amsr_setup"    # 이 스크립트가 만들다 만 폴더만 지운다
  git -C "$PX4" init -q; git -C "$PX4" remote add origin https://github.com/PX4/PX4-Autopilot.git
  git -C "$PX4" fetch -q --depth 1 origin tag v1.17.0; git -C "$PX4" -c advice.detachedHead=false checkout -q v1.17.0
  git -C "$PX4" submodule update -q --init --recursive --depth 1 --jobs 4
  G=$PX4/Tools/simulation/gz
  git -C "$G" fetch -q --depth 1 "$MODEL_REPO" "$MODEL_REV"; git -C "$G" checkout -q FETCH_HEAD -- models/amsr_vtol
  git -C "$G" apply --whitespace=nowarn "$HERE/px4/gz_models.patch"
  git -C "$PX4" apply --whitespace=nowarn "$HERE/px4/px4_v1.17.0.patch"
  touch "$PX4/.amsr_patched"
fi
make -C "$PX4" px4_sitl_default

echo "[2/4] 미션 코드(krac24): $WS"
if [ ! -e "$WS" ]; then
  rm -rf "$WS.tmp"; git clone -q "$KRAC_REPO" "$WS.tmp"; git -C "$WS.tmp" -c advice.detachedHead=false checkout -q "$KRAC_REV"
  rm -rf "$WS.tmp"/{build,install,log}    # 저장소에 든 빌드 결과는 다른 PC에서 쓸 수 없다
  mv "$WS.tmp" "$WS"
else echo "  이미 있는 폴더를 그대로 씁니다"; fi
if [ ! -e "$WS/install/setup.bash" ]; then
  source /opt/ros/humble/setup.bash
  (cd "$WS" && colcon build --symlink-install --base-paths src --packages-select krac_interfaces krac_control krac_mission krac_utils krac_vision)
fi

echo "[3/4] 상자와 마커 모델: ~/.gz/fuel/models"
for m in box land_marker v_marker; do D=$HOME/.gz/fuel/models/$m
  if [ -e "$D" ]; then echo "  이미 있음: $m"; else mkdir -p "$(dirname "$D")"; cp -r "gazebo/fuel_models/$m" "$D"; sed "s#@HOME@#$HOME#" "$D/model.sdf.in" > "$D/model.sdf"; rm "$D/model.sdf.in"; fi
done
sed "s#@HOME@#$HOME#" gazebo/models/box/model.sdf.in > gazebo/models/box/model.sdf

echo "[4/4] 파이썬 패키지 확인"
PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION=python python3 -c 'import cv2, numpy, torch, ultralytics; cv2.aruco; from gz.transport13 import Node; from gz.msgs10 import pose_v_pb2' || { echo "위의 빠진 패키지를 README의 준비 항목대로 설치하세요."; exit 1; }
echo; echo "설치 완료. 다음: gazebo/run_mission.sh --auto-grip"
