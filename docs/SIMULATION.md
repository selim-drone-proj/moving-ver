# 가상 자율비행과 RViz 화면 (odor_sim)

드론 없이 PC 에서 자율비행을 돌려 보고, 실제 드론 데이터도 같은 화면으로 봅니다.

![RViz 화면. 축사 풍하 쪽을 격자로 비행하며 만든 악취 지도](img/sim_rviz.png)

- **가상 Pixhawk** 는 ArduPilot SITL 입니다. 실기체와 같은 비행 펌웨어를 PC 에서 돌립니다.
- `fc_state_node`, `odor_sample_node`, `csv_logger_node` 는 **실기체와 같은 노드**입니다. 센서 노드 자리에만 가상 악취 노드가 들어갑니다.
- 이 패키지는 지상 PC 용입니다. 드론 Pi 에는 필요 없습니다.

```
 sim.launch.py
 ArduPilot SITL ──MAVLink──▶ mavros ──▶ fc_state_node ──/drone/state──┬─▶ odor_sample_node ──/odor/sample──▶ rviz_node ──▶ RViz2
      ▲                        ▲                                      ▼          ▲                 └─▶ csv_logger_node
      └── 미션, 시동, 모드 ──── mission_node            plume_gas_node ──/odor/gas┘
```

## 1. 설치 (Ubuntu 24.04 PC 또는 WSL2, x86_64)

```bash
sudo apt install ros-jazzy-desktop ros-jazzy-mavros ros-jazzy-mavros-extras python3-colcon-common-extensions curl
sudo /opt/ros/jazzy/lib/mavros/install_geographiclib_datasets.sh      # 한 번만. 없으면 mavros 가 바로 죽는다

cd ~/moving-ver
bash tools/get_sitl.sh                       # 가상 Pixhawk 받기 (약 7 MB, 빌드 필요 없음)
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
```

### Ubuntu 22.04 라면 (conda 사용)

Jazzy 의 apt 패키지는 24.04 용이라 22.04 에는 설치되지 않습니다. OS 를 올리지 않고 conda(Miniconda, Anaconda, Miniforge) 안에 설치합니다
([RoboStack](https://robostack.github.io/)). `~/.bashrc` 에 `source /opt/ros/humble/setup.bash` 가 있으면 섞이지 않게 주석 처리하고 새 터미널에서 시작합니다.

```bash
conda create -y -n ros_jazzy --override-channels -c robostack-jazzy -c conda-forge \
  ros-jazzy-ros-core ros-jazzy-rviz2 ros-jazzy-rviz-default-plugins ros-jazzy-mavros ros-jazzy-mavros-extras \
  ros-jazzy-nav-msgs ros-jazzy-visualization-msgs ros-jazzy-tf2-ros ros-jazzy-ament-cmake \
  ros-jazzy-rosidl-default-generators colcon-common-extensions compilers cmake ninja pytest pyserial
conda activate ros_jazzy

mkdir -p ~/.odor_sim/geographiclib            # mavros 가 쓰는 지오이드 파일 (install_geographiclib_datasets.sh 대신)
curl -L https://downloads.sourceforge.net/project/geographiclib/geoids-distrib/egm96-5.tar.bz2 | tar xj -C ~/.odor_sim/geographiclib
conda env config vars set GEOGRAPHICLIB_DATA=$HOME/.odor_sim/geographiclib
conda deactivate && conda activate ros_jazzy

cd ~/moving-ver && bash tools/get_sitl.sh
cd ros2_ws && colcon build --symlink-install && source install/setup.bash
```

새 터미널을 열 때마다 `conda activate ros_jazzy` 와 `source ~/moving-ver/ros2_ws/install/setup.bash` 를 실행합니다.

### SITL 버전

실제 Pixhawk 와 같은 버전으로 맞추려면 `bash tools/get_sitl.sh stable-4.6.3` 처럼 버전을 적습니다.

## 2. 가상 비행

```bash
ros2 launch odor_sim sim.launch.py                               # 이륙 -> 격자 비행 -> 복귀, 착륙 (약 4 분)
ros2 launch odor_sim sim.launch.py inspect_peak:=true            # + 농도가 가장 높았던 곳을 다시 찾아가 15 초 측정 (약 5 분)
ros2 launch odor_sim sim.launch.py sensor:=real                  # 실제 센서의 응답시간과 분해능 적용 (5장)
ros2 launch odor_sim sim.launch.py fc_params:=~/octo_01.param    # 실제 Pixhawk 설정 반영 (3장)
ros2 launch odor_sim sim.launch.py mission:=false gcs_url:=udp://@127.0.0.1:14550   # 지상국 프로그램으로 직접 조종
```

- 처음 20~30 초는 위치 추정이 안정되기를 기다립니다. 이때 빨간 `Arm: Need Position Estimate`, `Accels inconsistent` 가 나오는 것은 정상입니다.
- 비행 기록은 `~/odor_logs/sim/` 에 CSV, JSONL 로 남습니다. 모든 가스 값에 `SIMULATED`(2048) 비트가 켜져 있습니다.
- 좌표, 바람, 격자 크기, 고도, 속도는 `config/sim.yaml`. 복사해서 고친 뒤 `params:=<파일>` 로 줄 수 있습니다.

## 3. 실제 드론 정보 반영하기

| 무엇 | 어디에 |
|---|---|
| 시험 현장 좌표, 축사 위치, 바람 | `config/sim.yaml` |
| 비행 속도, 복귀 고도, 배터리 안전장치 | Mission Planner 에서 저장한 `.param` 파일을 `fc_params:=` 로 |
| 기체 무게, 호버 스로틀, 전류 | `config/octo_t1000.json` (**지금은 임시값.** 첫 호버 비행 뒤 `.bin` 기록으로 교체) |

`.param` 에서 센서 보정, 포트, 모터, 자세 제어 이득(PID)은 일부러 뺍니다. 실물 기체에 맞춘 값이라 가상 기체에 넣으면 틀린 결과가 나옵니다.
**따라서 PID 가 맞는지, 실물이 안정하게 뜨는지는 이 시뮬레이션으로 확인할 수 없습니다.**

ArduCopter 4.7 부터 설정 이름과 단위가 바뀌었습니다 (`RTL_ALT` cm -> `RTL_ALT_M` m, `WPNAV_SPEED` cm/s -> `WP_SPD` m/s, `SR2_*` -> `MAVn_*`).
SITL 은 모르는 이름을 조용히 무시하므로, `.param` 을 넣을 때는 SITL 을 실제 FC 와 같은 버전으로 받으십시오.

## 4. 실제 드론 데이터를 같은 화면으로 보기

```bash
ros2 launch odor_sim view.launch.py                                          # 실시간 (드론 Pi 와 같은 네트워크, 같은 ROS_DOMAIN_ID)
ros2 launch odor_sim view.launch.py replay:=~/odor_logs/odor_<시각>.jsonl speed:=4     # 비행 기록 재생
```

받기만 하고 명령은 보내지 않습니다. 원점은 처음 받은 위치입니다. 실시간 보기는 가짜 드론(`fake.launch.py`)으로만 확인했고 실기체로는 아직 해 보지 않았습니다.

## 5. 결과를 볼 때 주의할 것

**악취 농도는 시연용으로 부풀린 값입니다.** 기본 발생량 13 g/s 는 지도 색이 잘 보이게 정한 값입니다.
영국 정부의 배출계수(30 kg 넘는 돼지, 전면 슬랫 돈사 [2.813 kg/마리/년](https://www.gov.uk/guidance/ammonia-emission-factors-for-pig-and-poultry-screening-modelling-and-reporting))로
1,000 마리를 계산하면 약 0.09 g/s 이고, 같은 모델에서 고도 15 m 최고 농도는 약 0.04 ppm 입니다.
NH3 센서(SEN0469)의 분해능은 [1 ppm](https://wiki.dfrobot.com/sen0475/) 이라 이 농도는 읽히지 않습니다. `source_nh3_gps:=0.09 sensor:=real` 로 직접 볼 수 있습니다.

**센서 응답이 느리면 지도가 어긋납니다.** 같은 경로(5 m/s, 줄 간격 20 m)를 두 번 비행한 결과:

| | `sensor:=ideal` | `sensor:=real` |
|---|---|---|
| 적용한 특성 | 바로 반응 | T90 NH3 150 초, H2S 30 초, 분해능 1 ppm (제조사 사양의 상한) |
| 지도와 참값의 상관계수 | 0.95 | 0.18 |
| 찾은 최고점 (동, 북 m). 참값은 (-13, 60) | (12, 58) | (68, 2) |
| NH3 최대 | 6.2 ppm | 2.0 ppm |

실제 비행 전에 낮은 고도, 느린 속도, 지점마다 멈춰서 재는 방식을 검토해야 합니다.

그 밖에 이 시뮬레이션이 다루지 않는 것: 프로펠러 바람이 센서에 주는 영향, 진동, 배선, 돌풍, 장애물, 카메라와 TFmini.

## 6. 안전장치

`mission_node` 는 시동을 걸고 이륙시킵니다. 실기체에서 돌지 않도록 막아 두었습니다.

1. FC 에 SITL 에만 있는 파라미터(`SIM_SPEEDUP`)가 없으면 아무 명령도 보내지 않고 끝냅니다.
2. `/mavros/state` 를 내는 곳이 둘 이상이면 끝냅니다.
3. `sim.launch.py` 의 모든 노드는 이 PC 안에서만 통신합니다 (`ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`).
4. 비행 중 사람이 모드를 바꾸면 자동 진행을 멈춥니다.

1, 2 는 `test/test_sim_ros.py` 가 확인합니다. **드론 Pi 에서 `mission_node` 를 실행하지 마십시오.**

## 7. 막힐 때

| 증상 | 확인 |
|---|---|
| `SITL 실행 파일이 없다` | `bash tools/get_sitl.sh` |
| mavros 가 바로 죽고 `GeographicLib exception` | 1장의 `install_geographiclib_datasets.sh` |
| `포트 5760` 오류, 또는 두 번째 실행이 안 됨 | 먼저 띄운 SITL 이 남아 있음. `pkill arducopter` |
| RViz 가 느리거나 검은 화면 (WSL2, 가상 머신) | `export LIBGL_ALWAYS_SOFTWARE=1` 뒤 다시 실행 |
