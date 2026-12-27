"""
실제 ROS 2 로 하는 시험. ROS 가 없는 PC 에서는 건너뛴다. SITL 은 필요 없다.

    cd ros2_ws && colcon build && source install/setup.bash
    python3 -m pytest -q src/odor_sim/test
"""
import json
import math
import os
import threading
import time
from pathlib import Path

import pytest

os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"       # 시험이 실제 드론과 섞이지 않게
os.environ.setdefault("ROS_DOMAIN_ID", "77")
rclpy = pytest.importorskip("rclpy")
pytest.importorskip("odor_msgs.msg")
pytest.importorskip("mavros_msgs.msg")

from mavros_msgs.msg import State  # noqa: E402
from mavros_msgs.srv import CommandBool, CommandLong, SetMode, WaypointPush  # noqa: E402
from rcl_interfaces.msg import ParameterType, ParameterValue  # noqa: E402
from rcl_interfaces.srv import GetParameters  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402

from odor_msgs.msg import DroneState, GasReading, OdorSample  # noqa: E402
from odor_sim import mission_node, replay_node, rviz_node  # noqa: E402

EXAMPLES = Path(__file__).resolve().parents[4] / "interfaces" / "examples"


@pytest.fixture()
def ros():
    rclpy.init()
    ex = MultiThreadedExecutor(4)
    threading.Thread(target=ex.spin, daemon=True).start()
    yield ex
    ex.shutdown()
    rclpy.try_shutdown()


class FakeFc:
    """명령을 받기만 하고 적어 두는 가짜 mavros"""

    def __init__(self, ex, simulator: bool, publishers=1):
        self.node = rclpy.create_node("fake_mavros")
        self.calls = []
        self.simulator = simulator
        self.pubs = [self.node.create_publisher(State, "/mavros/state", 10) for _ in range(publishers)]
        self.node.create_timer(0.1, lambda: [p.publish(State(connected=True, mode="STABILIZE")) for p in self.pubs])
        self.node.create_service(GetParameters, "/mavros/param/get_parameters", self.on_param)
        for typ, name in ((CommandBool, "/mavros/cmd/arming"), (SetMode, "/mavros/set_mode"),
                          (CommandLong, "/mavros/cmd/command"), (WaypointPush, "/mavros/mission/push")):
            self.node.create_service(typ, name, lambda req, res, n=name: self.calls.append(n) or res)
        ex.add_node(self.node)

    def on_param(self, req, res):
        typ = ParameterType.PARAMETER_DOUBLE if self.simulator else ParameterType.PARAMETER_NOT_SET
        res.values = [ParameterValue(type=typ) for _ in req.names]
        return res


def run_mission(ex, timeout):
    node = mission_node.MissionNode()
    node.sim_check_s = 2.5
    ex.add_node(node)
    t = threading.Thread(target=node.run, daemon=True)
    t.start()
    t.join(timeout)
    assert not t.is_alive()


def test_mission_refuses_real_flight_controller(ros):
    fc = FakeFc(ros, simulator=False)
    run_mission(ros, 15)
    assert fc.calls == []                    # 시동, 모드, 미션, 명령 무엇도 보내지 않는다


def test_mission_refuses_when_two_drones_are_visible(ros):
    fc = FakeFc(ros, simulator=True, publishers=2)
    time.sleep(1.0)
    run_mission(ros, 15)
    assert fc.calls == []


def test_build_mission_layout():
    pts = [(35.0, 127.0), (35.1, 127.1)]
    m = mission_node.build_mission(pts, 15.0, 5.0, rtl_at_end=True)
    assert [w.command for w in m] == [16, 22, 178, 16, 16, 20]
    assert m[1].z_alt == 15.0 and m[2].param2 == 5.0 and (m[3].x_lat, m[3].z_alt) == (35.0, 15.0)
    assert [w.command for w in mission_node.build_mission(pts, 15.0, 5.0, rtl_at_end=False)][-1] == 16


def drone(lat, lon, alt=15.0, yaw=0.0, in_air=True):
    d = DroneState()
    d.header.frame_id = "octo_01"
    d.latitude, d.longitude, d.altitude_rel, d.yaw_deg, d.in_air = lat, lon, alt, yaw, in_air
    return d


def test_rviz_node_ignores_ground_and_invalid_samples(ros):
    n = rviz_node.RvizNode()
    for d, nh3, flags in ((drone(35.8242, 127.148, in_air=False), 9.0, 0),                 # 지상
                          (drone(35.8242, 127.148), 9.0, GasReading.FLAG_WARMUP),         # 예열 중
                          (drone(35.8242, 127.148), float("nan"), GasReading.FLAG_NH3_INVALID),
                          (drone(float("nan"), float("nan")), 9.0, 0),                    # 위치 모름
                          (drone(35.8242, 127.148), 2.0, GasReading.FLAG_SIMULATED)):
        s = OdorSample(drone=d)
        s.gas.nh3_ppm, s.gas.flags = nh3, flags
        n.on_sample(s)
    assert [round(q[3], 3) for q in n.samples] == [2.0]
    n.on_drone(drone(35.8242, 127.148))
    n.draw_drone()
    n.draw_slow()


def test_drone_nose_points_along_yaw():
    """yaw 는 동쪽 0, 반시계 +. 90 이면 기수(몸체 x 축)가 북쪽"""
    v = rviz_node.RvizNode.rotate(rviz_node.quat(0, 0, 90), (1.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert list(v) == pytest.approx([0, 1, 0], abs=1e-9)


def test_ramp_ends():
    assert rviz_node.ramp(-1, 6).r == pytest.approx(0.27) and rviz_node.ramp(99, 6).r == pytest.approx(0.99)


def test_replay_loads_example_and_blends(tmp_path):
    rec = json.loads((EXAMPLES / "odor_sample.json").read_text(encoding="utf-8"))
    rows = []
    for stamp in ("2026-10-10T05:12:33.000Z", "2026-10-10T05:12:34.000Z", "2026-10-10T06:00:00.000Z"):
        rows.append(json.dumps({**rec, "stamp": stamp}))
    f = tmp_path / "odor.jsonl"
    f.write_text("\n".join(rows + [json.dumps({"type": "device_health", "stamp": "x"}), ""]), encoding="utf-8")
    assert [t for t, _ in replay_node.load(str(f))] == [0.0, 1.0, 1.0 + replay_node.MAX_GAP_S]     # 긴 공백은 줄인다
    m = replay_node.blend(drone(35.0, 127.0, yaw=179.0), drone(36.0, 127.0, yaw=-179.0), 0.5)
    assert m.latitude == pytest.approx(35.5) and abs(math.remainder(m.yaw_deg - 180.0, 360.0)) < 1e-3
    (tmp_path / "empty.jsonl").write_text("", encoding="utf-8")
    with pytest.raises(RuntimeError):
        replay_node.load(str(tmp_path / "empty.jsonl"))
