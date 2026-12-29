# A-tail VTOL 시뮬레이션 직접 돌리기 (PX4 v1.17.0 + JSBSim)

우리 기체 모델(JSBSim)을 실제 PX4 코드에 연결해 대회 경로를 자동으로 날리고, 고도·롤·모터 출력을 기록합니다.

## 1. 설치 (한 번만)

Ubuntu 22.04 또는 24.04, 빈 공간 약 2 GB, 인터넷이 필요합니다. 경로에 빈칸이 없는 폴더에 받아 주세요.

```bash
cd jsbsim        # 이 저장소의 폴더
./setup.sh
```

- 빠진 프로그램이 있으면 `sudo apt install ...` 명령을 보여 주고 멈춥니다. 그 명령을 실행한 뒤 `./setup.sh`를 다시 실행하세요.
- PX4 v1.17.0을 `jsbsim/PX4-Autopilot`에 새로 받습니다. `setup.sh`는 기존 `~/PX4-Autopilot`을 읽지도 바꾸지도 않습니다.
- 이미 빌드한 PX4 v1.17.0이 있으면 새로 받지 않아도 됩니다. 아래 "기존 PX4 쓰기"를 보세요.
- 마지막에 `설치 완료`가 나오면 됩니다. 4코어 PC에서 약 2분 걸렸고, 인터넷 속도에 따라 다릅니다.
- 지우려면 `jsbsim` 폴더만 삭제하면 됩니다.

### 기존 PX4 쓰기

먼저 버전과 빌드 여부를 확인합니다.

```bash
cd ~/PX4-Autopilot
git describe --tags                          # v1.17.0 으로 시작해야 함
git status --short                           # 직접 고친 파일 목록
ls build/px4_sitl_default/bin/px4            # 파일이 있어야 함
```

세 가지를 확인했으면 `./setup.sh` 대신 파이썬 환경만 만들고, 실행할 때 위치를 알려 줍니다.

```bash
cd jsbsim
unset PYTHONPATH
python3 -m venv venv
venv/bin/pip install -r requirements.txt
export AMSR_PX4=~/PX4-Autopilot              # 터미널을 새로 열 때마다
./run.py mod --name mod
```

- 시뮬은 기존 PX4의 빌드 결과를 읽기만 하고 폴더 안의 파일을 바꾸지 않습니다.
- 버전이 다르면 파라미터 이름과 천이 코드가 달라 이 설명서의 결과와 비교할 수 없습니다.
- 기존 폴더에서 고친 PX4 코드가 있으면 그 내용도 비행 결과에 들어갑니다.
- `./setup.sh build`는 묶음 안의 PX4만 빌드합니다. 기존 PX4의 코드를 고쳤다면 그 폴더에서 `make px4_sitl_default`로 빌드하세요.

### 새 천이 코드로 돌리기

위의 `./setup.sh`는 고치지 않은 정식 PX4를 받으므로 새 천이 코드(`VT_F_LIFT_*`)가 없습니다. 저장소 맨 위의 `./setup_gazebo.sh`로 만든 `~/PX4-1.17.0`을 쓰면 됩니다. `./setup.sh` 대신 파이썬 환경만 만들면 이 PX4를 자동으로 씁니다. `./setup.sh`를 이미 실행했다면 `export AMSR_PX4=~/PX4-1.17.0`을 먼저 입력하세요.

```bash
python3 -m venv venv
venv/bin/pip install -r requirements.txt
./run.py mod --name lift --set VT_F_LIFT_BLND=4
```

`now` 기체에는 켜지 마세요. 시뮬에서 7.8 m 떠올랐습니다.

## 2. 첫 비행

```bash
./run.py mod --view          # 추천 수정안을 3D 화면으로 실시간으로 보기
```

브라우저가 열리고 비행이 시작됩니다. 결과만 빨리 보려면 `--view`를 빼세요.

```bash
./run.py now --name now      # 지금 기체 + 실기체 파라미터(log_55)
./run.py mod --name mod      # 추천 수정안
./compare.py now mod         # 두 비행을 한 그래프에 겹쳐 보기
./view.py mod                # 끝난 비행을 3D로 다시 보기
```

약 5분짜리 비행이 1분 30초 안팎에 끝나고, 요약이 화면에 나옵니다. 아래와 비슷하면 정상입니다.

| | now | mod |
|---|---|---|
| 결과 | 착륙까지 완료 | 착륙까지 완료 |
| 비행 시간 / 에너지 | 306초 / 95 Wh | 315초 / 91 Wh |
| 고정익 천이 침하 | 7.4 m, 7.3 m | 5.5 m, 5.2 m |
| 고정익 비행 고도 | 13.2~31.8 m | 24.7~31.4 m |
| 최대 롤 | 53도 | 36도 |
| 호버 중 모터 한계 시간 | 67% | 0% |

침하 값은 실행할 때마다 0.5 m 정도 달라질 수 있습니다. 그보다 작은 차이로 좋아졌다고 판단하지 마세요.

두 묶음의 차이:

| | now | mod |
|---|---|---|
| 조종면 | 300~463 mm (기존) | 228~530 mm (확대) |
| 리프트 모터 | 똑바로 | 바깥으로 5도 |
| 파라미터 | log_55 실기체 값 + 아래 2개 변경 | `sim/data/recommended_params.txt` 적용 |
| 경로 | course | course |

`now`는 실기체 값에서 `VT_F_TR_OL_TM` 6→15, `WV_EN` 1→0만 바꿨습니다. 그대로 쓰면 시뮬에서 천이가 중단되고 RTL로 바뀝니다. 직접 보려면 `./run.py now --params log55`를 실행하세요.

## 3. 결과 파일 (`results/`)

- `이름.png`: 경로, 고도, 대기속도, 롤, 모터 명령 그래프. 노란 구간이 천이입니다.
- `이름.csv`: 초당 25번 기록. 엑셀이나 MATLAB에서 열 수 있습니다.
- `이름.json`: 사용한 옵션, 이벤트, PX4 메시지.

CSV 주요 열: `t` 시간(초), `n e h` 북·동·고도(m), `phi the psi` 롤·피치·기수(도), `phi_sp the_sp` 목표 롤·피치, `va` 대기속도(m/s), `al be` 받음각·옆미끄럼각(도), `vt` 비행 상태(1 고정익 천이, 2 회전익 천이, 3 회전익, 4 고정익), `P` 전력(W), `E` 누적 에너지(Wh), `m1~m4 push` 모터 명령(0~1), `ailL ailR tL tR` 서보 명령(-1~1), `T` 푸셔 추력(N).

## 4. 조건 바꾸기

```bash
# PX4 파라미터 바꾸기 (여러 개 가능)
./run.py mod --name slow_push --set VT_PSHER_SLEW=0.2 --set VT_ARSP_TRANS=19

# 남서쪽(225도)에서 부는 5 m/s 바람 + 돌풍 1 m/s
./run.py mod --name wind5 --wind 5 225 --gust 1

# 16 Ah 배터리 (8.49 kg, CG 64 mm)
./run.py mod --name b16 --battery 16

# 관성을 실측했다면 추정값 대비 배율로 (예: 1.3배)
./run.py mod --name inertia --inertia 1.3

# 기수를 고정한 호버. 225도 바람은 기체 오른쪽에서 직각으로 붑니다
./run.py mod --name hover5 --mission hover --wind 5 225

# 기체는 그대로 두고 파라미터만 추천값으로 (기울임이 없으면 MC_YAWRATE_P는 0.5)
./run.py now --name param_only --params mod --set MC_YAWRATE_P=0.5
```

전체 옵션은 `./run.py --help`로 볼 수 있습니다. `--params`에 `param set 이름 값` 형식의 파일을 주면 `now` 값 위에 그 파일의 값을 덮어씁니다.

여러 조건을 동시에 돌리려면 터미널마다 `--inst 1`, `--inst 2`처럼 번호를 다르게 주세요.

**한 번에 하나만 바꾸고 `compare.py`로 비교하세요.** 그래야 무엇이 결과를 바꿨는지 알 수 있습니다.

## 5. 화면으로 보기

### 3D 화면

```bash
./run.py mod --view              # 실시간. --speed 2 를 붙이면 두 배 빠르게
./view.py 이름                   # results/ 에 있는 비행 다시 보기
```

- 브라우저가 자동으로 열립니다. 열리지 않으면 터미널에 나온 `http://127.0.0.1:8765/` 주소를 여세요. 인터넷은 필요 없습니다.
- 시점은 뒤에서, 옆에서, 자유 시점, 전체 중에 고릅니다. 마우스로 끌면 자유 시점으로 바뀝니다.
- 파란 화살표는 리프트 모터, 주황 화살표는 푸셔의 명령 크기입니다. 왼쪽 막대가 빨간색이면 그 모터가 한계입니다.
- 지나온 길은 회전익이 파랑, 천이가 노랑, 고정익이 주황입니다. 점선은 계획 경로입니다.
- 아래 막대로 원하는 시각으로 갈 수 있습니다. 비행이 끝나도 화면은 남아 있고, 터미널에서 Ctrl+C를 누르면 끝납니다.
- 기체 모양은 PX4 폴더의 `Tools/simulation/gz/models/amsr_vtol` 메시(그리퍼 포함)입니다. `mod`를 골라도 조종면은 기존 크기로 보이지만, 계산에는 확대한 조종면이 들어갑니다.

### QGroundControl

QGroundControl을 먼저 켠 뒤 `--view`나 `--speed 1`로 실행하면 UDP 14550으로 자동 연결됩니다. 3D 화면과 함께 볼 수 있습니다. 다른 PX4 시뮬레이션은 끄고 실행하세요. 비행 중 QGroundControl에서 모드를 바꾸면 결과도 달라집니다.

## 6. 경로 바꾸기

기본 경로는 `sim/data/course.json`이고 위도·경도(WGS84)로 적혀 있습니다.

| 지점 | 용도 |
|---|---|
| L | 이륙, 착륙, 하기 |
| 7 | 천이 방향의 목표점, 역천이 시작 |
| 5, 6 | 고정익 경로점 |
| 9 | 구조물 잡기 (고도 10 m에서 15초 대기) |

비행 순서: L 이륙·천이 시작 → 7 → 5 → 6 → 7 역천이 시작 → 9 구조·천이 시작 → 7 → 6 → 5 → 7 역천이 시작 → L 착륙

L→7은 220 m, 9→7은 227 m입니다. 수정안의 천이에는 무풍에서 약 130~145 m, 뒷바람 5 m/s와 이륙 질량 8.49 kg에서 약 200 m가 필요해서, 천이가 7번 전에 끝나도록 5, 6, 7번을 함께 옮긴 좌표입니다.

지점 번호는 이전 미션(route2)을 QGroundControl에서 봤을 때의 번호입니다. 새 미션을 QGroundControl에서 보면 번호가 처음부터 다시 매겨지므로 다르게 보입니다.

**지금 좌표는 PX4 기본 위치(취리히)입니다.** 실제 대회장에서 돌리려면 파일을 복사해 `points`의 위도·경도와 `home_alt`(L지점 해발고도 m)를 바꾸세요. L지점이 시뮬의 출발점이 되고, QGroundControl 지도에도 그 위치로 나옵니다.

```bash
cp sim/data/course.json my_course.json      # 복사해서 좌표 고치기
./run.py mod --mission my_course.json --view
```

`mission`의 `do`에는 `takeoff`(이륙), `goto`(이동), `hold`(대기, `sec`초), `to_fw`(고정익 천이), `to_mc`(역천이), `land`(착륙)를 씁니다. `alt`는 L지점 기준 고도(m)입니다. 비행이 600초를 넘으면 `--tmax 900`처럼 늘리세요.

이전 경로는 `--mission route`, `--mission route2`로 돌릴 수 있습니다. `--mission krac24`는 Gazebo와 같은 `krac24.plan`입니다(구조 지점에서는 15초 대기).

## 7. 제어 알고리즘(PX4 코드) 고치기

고칠 곳은 `jsbsim/PX4-Autopilot` 안입니다.

- 천이: `src/modules/vtol_att_control/standard.cpp`의 `update_transition_state()`. `mc_weight`가 천이 중 리프트 모터의 비중입니다.
- 고정익 고도·속도: `src/lib/tecs/TECS.cpp`

```bash
./setup.sh build                  # 바뀐 부분만 다시 빌드
./run.py mod --name my_trans      # 비행
./compare.py mod my_trans         # 고치기 전과 비교
```

원래대로 돌리려면 `cd PX4-Autopilot && git checkout src`를 실행하고 다시 빌드하세요. 이 명령은 `src`에서 고친 내용을 모두 지웁니다.

## 8. 어떻게 돌아가나

1. `sim/gen_model.py`가 OpenVSP 공력 계수와 CFD 항력으로 JSBSim 기체 파일을 만듭니다. 질량, CG, 관성, 조종면, A-tail 효과가 들어갑니다.
2. `sim/plant.py`가 리프트 모터 4개, 푸셔, 서보의 힘을 계산해 JSBSim에 넣습니다.
3. `sim/fly.py`가 0.004초마다 가상 센서값을 PX4에 보내고, PX4가 모터·서보 명령을 돌려줄 때까지 기다립니다. PC가 느려도 계산 결과의 시간 간격은 같습니다.
4. `sim/report.py`가 요약과 그래프를 만듭니다.

기체를 바꾸려면 공력·관성은 `gen_model.py`, 모터 위치·지연은 `plant.py`를 고치면 됩니다. 이 둘은 다시 빌드할 필요가 없습니다. `propulsion.py`를 고쳤다면 `work/pusher_tab.npz`를 지워 푸셔 표를 다시 계산하게 하세요.

## 9. 믿을 수 있는 범위

- 관성은 추정값입니다. 실측하면 `--inertia` 또는 `gen_model.py`의 `I=`에 반영하세요.
- 리프트 추력 0.87, 로터 요 토크 0.5, 푸셔 0.75 배율은 log_55에 맞춘 값입니다(`run.py`의 `cal`).
- 실속 이후와 90도 옆바람의 공력 일부는 가정한 곡선입니다.
- log_55의 추락 과정은 재현하지 못했습니다. 시뮬 결과만 보고 실기체 파라미터를 바꾸지 마세요.
- 경로점 사이의 거리와 방향은 노트북의 SITL 미션 값입니다. 공식 좌표인지 확인되지 않았습니다.
- 9번에서 물건을 잡는 동작과 늘어나는 무게는 계산에 없습니다. 10 m에서 대기만 합니다.

## 10. 문제가 생기면

| 증상 | 할 일 |
|---|---|
| `PX4 빌드가 없습니다` | `./setup.sh`를 끝까지 실행 |
| `포트 ...를 이미 쓰고 있습니다` | `--inst` 번호를 바꾸기 |
| `PX4와 연결이 끊겼습니다` | `work/run번호/px4.log`의 마지막 부분 확인 |
| 그래프 한글이 네모로 나옴 | `sudo apt install fonts-nanum` 후 `rm -rf ~/.cache/matplotlib` |
| 3D 화면이 비어 있음 | 브라우저 설정에서 하드웨어 가속 켜기, 또는 Chrome으로 주소 열기 |
| 내려받는 중 끊김 | `./setup.sh` 다시 실행 |

해결되지 않으면 화면 마지막 30줄과 `px4.log`를 보내 주세요.
