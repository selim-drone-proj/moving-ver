"""
실제 드론 데이터를 같은 RViz 화면으로 보기. 받기만 하고 드론에 명령은 보내지 않는다.

    ros2 launch odor_sim view.launch.py                                  # 실시간: 드론 Pi 와 같은 네트워크, 같은 ROS_DOMAIN_ID
    ros2 launch odor_sim view.launch.py replay:=~/odor_logs/odor_20261228_050000Z.jsonl          # 비행 기록 재생
    ros2 launch odor_sim view.launch.py replay:=<파일> speed:=4 loop:=true
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SHARE = get_package_share_directory("odor_sim")


def _setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    actions = []
    if arg("replay"):       # 재생한 값이 실제 드론 토픽과 섞이지 않게 이 PC 안에서만
        actions += [SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST"),
                    Node(package="odor_sim", executable="replay_node", name="replay_node", output="screen",
                         parameters=[{"file": arg("replay"), "speed": float(arg("speed")),
                                      "loop": arg("loop").lower() == "true"}])]
    actions.append(Node(package="odor_sim", executable="rviz_node", name="rviz_node", output="screen",
                        parameters=[os.path.expanduser(arg("params"))]))
    if arg("rviz").lower() == "true":
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2", output="log",
                            arguments=["-d", os.path.join(SHARE, "rviz", "odor_sim.rviz")]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("replay", default_value="", description="비행 기록 odor_*.jsonl. 비우면 실시간"),
        DeclareLaunchArgument("speed", default_value="1.0", description="재생 배속"),
        DeclareLaunchArgument("loop", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("params", default_value=os.path.join(SHARE, "config", "view.yaml")),
        OpaqueFunction(function=_setup),
    ])
