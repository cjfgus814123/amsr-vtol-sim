#!/bin/bash
# 전체 미션을 상자 위치마다 한 번씩 돌린다. 사용자가 시뮬을 켜면 다음 비행을 시작하지 않는다.
# 사용법: fly_set.sh 이름 동,북,각도 [동,북,각도 ...]   (추가 옵션은 OPT 환경변수)
cd "$(dirname "$0")/.."; O=dev/$1.log; shift; : > "$O"
for b in "$@"; do
  if pgrep -x px4 >/dev/null || pgrep -f QGroundControl >/dev/null; then echo "다른 PX4 또는 QGC가 켜져 있어 멈춤" >> "$O"; break; fi
  echo "##### 상자 $b $OPT" >> "$O"
  env -u ROS_DOMAIN_ID -u ROS_LOCALHOST_ONLY ./run_mission.sh --headless --instance 8 --auto-grip --box "$b" $OPT >> "$O" 2>&1 < /dev/null
done; echo "##### 끝" >> "$O"
