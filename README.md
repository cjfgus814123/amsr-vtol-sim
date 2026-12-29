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
> - Gazebo는 기본으로 수정 기체(`mod`: 확대 조종면, 모터 5도)를 JSBSim과 같은 숫자로 날립니다. 지금 기체(`--craft now`)의 천이 침하는 Gazebo가 더 크게 나오니 JSBSim으로 판단하세요. 비교 결과는 [gazebo/README.md](gazebo/README.md)에 있습니다.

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
pip3 install --user "numpy<2" ultralytics pyulog matplotlib opencv-contrib-python kconfiglib jsonschema jinja2 pyros-genmsg future "empy<4"
```

개발한 PC에는 Gazebo Garden과 Harmonic이 함께 있고, ROS 연결은 `ros-humble-ros-gzgarden` 0.244.11, PX4는 Harmonic(`gz-sim8`)을 씁니다. ROS 연결 패키지(`ros_gz_bridge`, `ros_gz_image`)는 배포처마다 이름이 다르므로 본인 Gazebo에 맞는 것을 설치하세요. 그 밖의 버전: MAVROS 2.17.0, ultralytics 8.4.90, torch 2.9.1, numpy 1.26.4.

### 2. 설치와 실행

```bash
./setup_gazebo.sh
gazebo/run_mission.sh --auto-grip --box -26.0,-31.3,0
```

`setup_gazebo.sh`는 PX4를 `~/PX4-1.17.0`에 받아 빌드하고, 미션 코드는 이 저장소의 `ros2_ws/`에서 빌드합니다. PX4 위치를 바꾸려면 `PX4_DIR`을 설치할 때와 실행할 때 모두 지정하세요.

자세한 내용: [gazebo/README.md](gazebo/README.md)

## 궤적 비교와 유도·제어 확인 (RViz)

```bash
cd jsbsim && ./run.py mod --mission krac24 --name krac24_mod --set VT_F_LIFT_BLND=4 && cd ..   # Gazebo와 같은 미션을 JSBSim으로
analysis/trajectory.py                              # 가장 최근 Gazebo 비행과 JSBSim 비행 비교
analysis/trajectory.py 1229_235052_0 krac24_mod     # 비행을 직접 고르기
```

- RViz에 목표 경로(흰 점선), 두 비행의 궤적과 기체 자세가 겹쳐 나오고 반복 재생됩니다. 기체는 8배로 크게 그립니다. `Error color`를 켜면 경로 오차가 색으로 보입니다.
- 터미널에는 구간별 옆 오차와 고도 오차(유도), 목표 롤·피치와의 차이(제어), 두 궤적 사이의 거리가 나옵니다. 그래프는 `analysis/out/`에 저장됩니다. `--no-rviz`를 붙이면 RViz 없이 표와 그래프만 만듭니다.
- JSBSim 기본 미션(`course`)은 `krac24.plan`과 다른 경로입니다. 비교할 때는 `--mission krac24`로 날린 비행을 쓰세요. 경로가 다르면 경고가 나옵니다.
- JSBSim에는 비전 착륙과 미션 FSM이 없어, 구조 지점에서 15초 대기한 뒤 `krac24.plan`의 순서대로 다시 출발합니다.

## 무엇을 어디서 고치나

| 고칠 것 | 파일 | 고친 뒤 할 일 |
|---|---|---|
| 비행 경로 | `ros2_ws/src/krac_control/src/krac24.plan` | 바로 실행 |
| 카메라, YOLO, 마커 인식 | `ros2_ws/src/krac_vision/krac_vision/vision_tracker.py` | 바로 실행 |
| 임무 순서, 정밀 착륙 (**시뮬용**) | `gazebo/lander/vtol_fsm.cpp`, `precision_lander.cpp` | 바로 실행 (자동 빌드) |
| 임무 순서, 정밀 착륙 (**실기체용 원본**) | `ros2_ws/src/krac_control/src/vtol_fsm.cpp`, `precision_lander.cpp` | `./setup_gazebo.sh` |
| Gazebo 실행 순서와 옵션 | `gazebo/run_mission.sh`, `flight.py` | 바로 실행 |
| Gazebo 기체의 모양, 센서, 집게 | `px4/models/amsr_vtol/model.sdf` | 바로 실행 |
| Gazebo 기체의 질량, 공력, 모터, PX4 파라미터 | `jsbsim/sim/` (`gen_model.py`, `plant.py`, `data/params.json`) | `jsbsim/venv/bin/python gazebo/from_jsbsim.py` |
| 상자, 마커 모델 | `gazebo/models/box/`, `gazebo/fuel_models/`의 `model.sdf.in` | 바로 실행 |
| JSBSim 기체, 모터, 파라미터 | `jsbsim/sim/` | 바로 실행 |
| 천이 코드, 기체 설정 1984 | `~/PX4-1.17.0` (저장소 밖) | `make px4_sitl_default` 후 `px4/save.sh` |

- **`vtol_fsm.cpp`와 `precision_lander.cpp`는 두 벌입니다.** `gazebo/lander/`는 시뮬 카메라에 맞춘 보정값과 회전 부호가 들어 있어 실기체에 쓰면 안 됩니다. `run_mission.sh`는 이 시뮬용을 실행하고, `--lander-orig`를 붙이면 원본을 실행합니다.
- `run_mission.sh`는 `vision_tracker.py`와 기체 모델을 읽어 일부 값을 고친 사본으로 실행합니다. 고치는 목록은 [gazebo/README.md](gazebo/README.md)에 있습니다.
- PX4는 전체 용량이 커서 고친 부분만 `px4/*.patch`로 관리합니다. `px4/save.sh`가 `~/PX4-1.17.0`의 변경을 패치로 저장하므로, 천이 코드를 고친 날에는 꼭 실행한 뒤 커밋하세요.
- 기체 메시(`px4/models/amsr_vtol/meshes/`)를 바꾸면 `~/PX4-1.17.0/Tools/simulation/gz/models/amsr_vtol/meshes/`에도 복사해야 합니다.

고친 내용을 깃허브에 올리기:

```bash
cd ~/amsr-vtol-sim
git add -A
git commit -m "무엇을 고쳤는지"
git push
```

## 폴더

| 폴더 | 내용 |
|---|---|
| `jsbsim/` | JSBSim 기체 모델, 실행기, 3D 화면 |
| `analysis/` | 두 시뮬의 3차원 궤적 비교(RViz), 유도·제어 오차 |
| `gazebo/` | Gazebo 실행 스크립트, 시뮬용 착륙 노드와 FSM, 시뮬용 가중치, 상자와 마커 |
| `ros2_ws/src/` | ROS 2 미션 코드 원본, `krac24.plan`, 가중치 `best.pt` |
| `px4/` | PX4 v1.17.0 패치(천이 코드, 기체 설정 1984·4004, 월드)와 기체 모델 `amsr_vtol` |

`ros2_ws/src/`는 [krac24](https://github.com/cjfgus814123/krac24) `e71e4c4b`에서 옮겨 왔고, 이전 기록은 그 저장소에 있습니다. 옮기면서 `/home/kch`로 적힌 파일 경로만 상대 경로로 바꿨습니다. `ros2_ws/src/krac_mission/launch/`의 launch 파일은 예전 PX4 폴더(`~/PX4-Autopilot`)를 쓰는 옛 실행 방법이며, 지금은 `gazebo/run_mission.sh`를 씁니다.
