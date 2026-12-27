from glob import glob

from setuptools import find_packages, setup

package_name = "odor_sim"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/rviz", glob("rviz/*.rviz")),
    ],
    install_requires=["setuptools", "numpy"],
    zip_safe=True,
    maintainer="Drone_Stink team, selim-drone-proj",
    maintainer_email="dev@example.com",
    description="가상 자율비행(ArduPilot SITL)과 RViz2 화면",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "plume_gas_node = odor_sim.plume_gas_node:main",
            "mission_node = odor_sim.mission_node:main",
            "rviz_node = odor_sim.rviz_node:main",
            "replay_node = odor_sim.replay_node:main",
        ],
    },
)
