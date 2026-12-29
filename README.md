# AMSR A-tail VTOL 시뮬레이션 (JSBSim, Gazebo)

우리 기체를 PX4 1.17.0에 연결해 날리는 시뮬레이션 두 가지입니다.

| | JSBSim (`jsbsim/`) | Gazebo (`gazebo/`) |
|---|---|---|
| 확인할 것 | 천이 침하, 거리, 비행 시간, 바람 영향 | 임무 순서, 카메라, YOLO, 상자 잡기, 정밀 착륙 |
| 필요한 것 | Ubuntu 22.04 또는 24.04 | Ubuntu 22.04, ROS 2 Humble, Gazebo |
| 한 번 실행 | 1분 30초 안팎 | 5~7분 |

> **결과는 시뮬에서만 확인했습니다. 실기체에 그대로 옮기지 마세요.**
> - Gazebo의 위치 보정값, 회전 부호, 카메라 상수는 시뮬 카메라에 맞춘 값입니다.
> - `gazebo/weights/box_sim.pt`는 시뮬 영상으로 추가 학습한 가중치입니다.
> - 새 천이 코드(`VT_F_LIFT_BLND`)는 실기체에서 시험하지 않았습니다.
> - Gazebo 모델의 날개 면적은 1.0 m²로 실제(0.419 m²)보다 큽니다. 비행 성능은 JSBSim으로 판단하고, 두 시뮬의 수치를 직접 비교하지 마세요.

## JSBSim만 쓰기

```bash
cd jsbsim
./setup.sh
./run.py mod --view
```

자세한 내용: [jsbsim/README.md](jsbsim/README.md)

## Gazebo까지 쓰기

### 1. 준비

[ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html)과 [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/install_ubuntu/)을 먼저 설치하고, 나머지를 설치합니다.

```bash
sudo apt install ros-humble-mavros ros-humble-mavros-extras ros-humble-cv-bridge python3-colcon-common-extensions
sudo /opt/ros/humble/lib/mavros/install_geographiclib_datasets.sh
pip3 install --user "numpy<2" ultralytics opencv-contrib-python kconfiglib jsonschema jinja2 pyros-genmsg future "empy<4"
```

개발한 PC에는 Gazebo Garden과 Harmonic이 함께 있고, ROS 연결은 `ros-humble-ros-gzgarden` 0.244.11, PX4는 Harmonic(`gz-sim8`)을 씁니다. ROS 연결 패키지(`ros_gz_bridge`, `ros_gz_image`)는 배포처마다 이름이 다르므로 본인 Gazebo에 맞는 것을 설치하세요. 그 밖의 버전: MAVROS 2.17.0, ultralytics 8.4.90, torch 2.9.1, numpy 1.26.4.

### 2. 설치와 실행

```bash
./setup_gazebo.sh
gazebo/run_mission.sh --auto-grip --box -26.0,-31.3,0
```

`setup_gazebo.sh`는 `~/PX4-1.17.0`, `~/ros2_ws`, `~/.gz/fuel/models`에 설치합니다. 이미 있는 폴더는 덮어쓰지 않습니다. 위치를 바꾸려면 `PX4_DIR`과 `ROS2_WS`를 설치할 때와 실행할 때 모두 지정하세요.

자세한 내용: [gazebo/README.md](gazebo/README.md)

## 코드가 있는 곳

| 내용 | 위치 |
|---|---|
| JSBSim 기체 모델, 실행기, 3D 화면 | `jsbsim/` |
| Gazebo 실행 스크립트, 착륙 노드와 미션 FSM 수정본, 시뮬용 가중치 | `gazebo/` |
| 상자, 구조 지점 판, 홈 마커 | `gazebo/fuel_models/` |
| 새 천이 코드, 기체 설정 1984·4004 | `px4/px4_v1.17.0.patch` (정식 v1.17.0 기준) |
| Gazebo 월드, `standard_vtol` 수정 | `px4/gz_models.patch` |
| 기체 모델 `amsr_vtol`(메시 포함) | [PX4-Autopilot](https://github.com/cjfgus814123/PX4-Autopilot) `be565234`. 설치할 때 자동으로 받음 |
| ROS 2 미션 코드, `krac24.plan`, `best.pt` | [krac24](https://github.com/cjfgus814123/krac24) `e71e4c4b`. 설치할 때 자동으로 받음 |

두 저장소의 버전은 `setup_gazebo.sh`에 고정돼 있습니다. 그쪽 코드를 고치면 `MODEL_REV`나 `KRAC_REV`도 바꾸세요.
