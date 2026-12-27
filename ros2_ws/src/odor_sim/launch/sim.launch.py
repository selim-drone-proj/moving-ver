"""
가상 자율비행: ArduPilot SITL(가상 Pixhawk) + mavros + 이동형 노드 + 가상 악취 + 자율비행 + RViz2

    ros2 launch odor_sim sim.launch.py                               # 격자 비행 한 번
    ros2 launch odor_sim sim.launch.py inspect_peak:=true            # 농도가 가장 높은 곳을 다시 찾아가 측정
    ros2 launch odor_sim sim.launch.py sensor:=real                  # 센서 응답시간(T90)과 분해능 적용
    ros2 launch odor_sim sim.launch.py fc_params:=~/octo_01.param    # 실제 Pixhawk 설정 중 비행 동작 값 반영
    ros2 launch odor_sim sim.launch.py mission:=false                # 이륙은 직접 (QGroundControl 등)
    ros2 launch odor_sim sim.launch.py gcs_url:=udp://@127.0.0.1:14550   # 지상국 프로그램도 같이 연결

처음 한 번 tools/get_sitl.sh 로 SITL 실행 파일을 받아 둔다. 시나리오(좌표, 바람, 격자)는 config/sim.yaml.
모든 노드는 이 PC 안에서만 통신한다 (ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST).
같은 네트워크의 실제 드론에 명령이 가지 않게 하려는 것이니 풀지 말 것.
"""

import os
import shutil
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable, Shutdown)
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from odor_sim import fc_params

SHARE = get_package_share_directory("odor_sim")
# 이 launch 인자들은 비워 두면 sim.yaml 값을 쓴다
OVERRIDES = {"inspect_peak": lambda s: s.lower() in ("true", "1"), "sensor": str, "source_nh3_gps": float}


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    params = os.path.expanduser(arg("params"))
    with open(params, encoding="utf-8") as f:
        sc = yaml.safe_load(f)["/**"]["ros__parameters"]
    over = {k: conv(arg(k)) for k, conv in OVERRIDES.items() if arg(k)}

    sitl = os.path.expanduser(arg("sitl_bin"))
    if not os.access(sitl, os.X_OK):
        raise RuntimeError(f"SITL 실행 파일이 없다: {sitl}\n  저장소에서 bash tools/get_sitl.sh 를 먼저 실행할 것")

    # SITL 에 넣을 설정: 기본값 -> 바람 -> 실제 Pixhawk 설정 (뒤의 것이 이긴다)
    run_dir = os.path.expanduser(arg("run_dir"))
    os.makedirs(run_dir, exist_ok=True)
    shutil.copy(os.path.join(SHARE, "config", "octo_t1000.json"), run_dir)     # SITL 은 모델 파일의 절대 경로를 못 읽는다
    extra = {"SIM_WIND_DIR": sc["wind_from_deg"], "SIM_WIND_SPD": sc["wind_speed_mps"]}
    actions = [SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")]
    if arg("fc_params"):
        with open(os.path.expanduser(arg("fc_params")), encoding="utf-8", errors="replace") as f:
            real = fc_params.parse(f.read())
        used = fc_params.for_sim(real)
        extra.update(used)
        actions.append(LogInfo(msg=f"실제 FC 설정 {len(real)} 개 중 {len(used)} 개 반영: {', '.join(sorted(used))}"))
    with tempfile.NamedTemporaryFile("w", dir=run_dir, prefix="scenario_", suffix=".param", delete=False) as f:
        f.write(fc_params.dump(extra))
    defaults = ",".join([os.path.join(SHARE, "config", "sitl_octo.param"), f.name])
    home = f"{sc['origin_lat']},{sc['origin_lon']},{sc['origin_alt_msl']},{sc['origin_heading_deg']}"

    def node(package, name, **kw):
        return Node(package=package, executable=name, name=name, output="screen", parameters=[params, over], **kw)

    actions += [
        ExecuteProcess(name="sitl", cwd=run_dir, output="log", on_exit=Shutdown(reason="SITL 이 끝남"), cmd=[
            sitl, "--model", "octa:octo_t1000.json", "--home", home, "--defaults", defaults, "--wipe"]),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(get_package_share_directory("mavros"), "launch", "apm.launch")),
            launch_arguments={"fcu_url": "tcp://127.0.0.1:5760", "gcs_url": arg("gcs_url")}.items()),
        node("odor_drone", "fc_state_node"),        # 여기부터 두 개는 실기체와 같은 노드
        node("odor_drone", "odor_sample_node"),
        node("odor_sim", "plume_gas_node"),         # 실기체의 gas_i2c_node 자리
        node("odor_sim", "rviz_node"),
    ]
    if arg("log").lower() == "true":
        actions.append(Node(package="odor_drone", executable="csv_logger_node", name="csv_logger_node",
                            output="screen", parameters=[{"log_dir": os.path.expanduser(arg("log_dir"))}]))
    if arg("mission").lower() == "true":
        actions.append(node("odor_sim", "mission_node"))
    if arg("rviz").lower() == "true":
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
                            arguments=["-d", os.path.join(SHARE, "rviz", "odor_sim.rviz")]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=os.path.join(SHARE, "config", "sim.yaml"), description="시나리오 파일"),
        DeclareLaunchArgument("sitl_bin", default_value="~/.odor_sim/arducopter", description="ArduPilot SITL 실행 파일"),
        DeclareLaunchArgument("run_dir", default_value="~/.odor_sim/run", description="SITL 이 임시 파일을 쓰는 폴더"),
        DeclareLaunchArgument("fc_params", default_value="", description="실제 Pixhawk 에서 저장한 .param 파일"),
        DeclareLaunchArgument("gcs_url", default_value="", description="지상국 프로그램 주소"),
        DeclareLaunchArgument("mission", default_value="true", description="자율비행 자동 시작"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("log", default_value="true", description="비행 기록 CSV, JSONL 저장"),
        DeclareLaunchArgument("log_dir", default_value="~/odor_logs/sim", description="실제 비행 기록과 섞이지 않게 따로 둔다"),
        DeclareLaunchArgument("inspect_peak", default_value="", description="true | false (비우면 sim.yaml)"),
        DeclareLaunchArgument("sensor", default_value="", description="ideal | real (비우면 sim.yaml)"),
        DeclareLaunchArgument("source_nh3_gps", default_value="", description="암모니아 발생량 g/s (비우면 sim.yaml)"),
        OpaqueFunction(function=_setup),
    ])
