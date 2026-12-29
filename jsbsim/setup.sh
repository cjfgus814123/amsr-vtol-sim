#!/usr/bin/env bash
# 설치: ./setup.sh          PX4 코드를 고친 뒤 다시 빌드: ./setup.sh build
# 모든 것을 이 폴더 안에만 설치한다. ~/PX4-Autopilot 등 기존 폴더는 읽거나 바꾸지 않는다.
set -euo pipefail
cd "$(dirname "$(readlink -f "$0")")"
unset PYTHONPATH
PX4=PX4-Autopilot

if [[ "$PWD" == *" "* ]]; then echo "폴더 경로에 빈칸이 있으면 빌드가 실패합니다. 다른 위치로 옮기세요: $PWD"; exit 1; fi
need=()
for p in git make cmake ninja-build g++ python3-venv python3-dev fonts-nanum; do
  dpkg-query -W -f='${Status}' "$p" 2>/dev/null | grep -q 'ok installed' || need+=("$p")
done
if ((${#need[@]})); then
  echo "먼저 아래 명령으로 필요한 프로그램을 설치한 뒤 ./setup.sh 를 다시 실행하세요."
  echo "  sudo apt update && sudo apt install -y ${need[*]}"
  exit 1
fi

if [[ "${1:-}" != build ]]; then
  echo "[1/3] 파이썬 환경"
  [ -x venv/bin/pip ] || { rm -rf venv; python3 -m venv venv; }
  venv/bin/pip install -q --upgrade pip
  venv/bin/pip install -q -r requirements.txt
  echo "[2/3] PX4 v1.17.0 내려받기"
  if [ ! -e "$PX4/.clone_done" ]; then
    rm -rf "$PX4"
    git -c advice.detachedHead=false clone -q --depth 1 -b v1.17.0 https://github.com/PX4/PX4-Autopilot.git "$PX4"
    touch "$PX4/.clone_done"
  fi
fi

echo "[3/3] PX4 빌드 (처음에는 몇 분 걸립니다)"
A=ROMFS/px4fmu_common/init.d-posix/airframes
cp sim/data/1085_jsbsim_amsr_vtol "$PX4/$A/"
grep -q 1085_jsbsim_amsr_vtol "$PX4/$A/CMakeLists.txt" ||
  sed -i 's/^\t3010_jsbsim_quadrotor_x$/\t1085_jsbsim_amsr_vtol\n&/' "$PX4/$A/CMakeLists.txt"
# Gazebo는 쓰지 않으므로 설치돼 있어도 빌드에서 뺀다
export PATH="$PWD/venv/bin:$PATH"
make -C "$PX4" px4_sitl_default CMAKE_ARGS="-DCMAKE_DISABLE_FIND_PACKAGE_gz-transport=ON"
[ -x "$PX4/build/px4_sitl_default/bin/px4" ]
echo; echo "설치 완료. 다음: ./run.py mod"
