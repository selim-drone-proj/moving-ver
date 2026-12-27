"""
plume_gas_node
--------------
드론 위치에 따라 달라지는 가상 악취 값. odor_drone 의 fake_gas_node 와 같은 토픽을 같은 형식으로 낸다.

    /drone/state -> [가상 플룸 + 센서 응답] -> /odor/gas (1 Hz), /health/mob_01 (10 초)

- flags 에는 항상 FLAG_SIMULATED. 분석할 때 이 비트로 걸러낼 것 (http_uplink_node 도 이 값은 서버로 안 보낸다)
- sensor: ideal = 바로 반응, real = SEN0469, SEN0467 의 응답시간(T90 150 초, 30 초)과 분해능(1 ppm) 적용
- /odor_viz/plume: RViz 용 연기 입자. 참값을 보여 주는 그림일 뿐 드론은 이 정보를 쓰지 않는다
"""

import math
import random

import numpy as np
from geometry_msgs.msg import Point
from rclpy.node import Node
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker

from odor_drone.fake_values import fake_gas
from odor_msgs.msg import DeviceHealth, DroneState, GasReading

from . import __version__, node_main
from .geo import LocalFrame, downwind_axes
from .plume import RESOLUTION_PPM, T90_S, Plume, SensorLag, sigmas

READ_HZ = 1.0
PUFFS = 700
PUFF_RANGE_M = 190.0


class PlumeGasNode(Node):
    def __init__(self):
        super().__init__("plume_gas_node")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.device_id = p("device_id", "mob_01")
        self.frame = LocalFrame(p("origin_lat", 35.8242), p("origin_lon", 127.1480))
        self.plume = Plume((p("barn_east_m", -50.0), p("barn_north_m", 60.0)), p("source_height_m", 5.0),
                           p("source_nh3_gps", 13.0), p("wind_from_deg", 270.0), p("wind_speed_mps", 3.0),
                           p("stability", "B"), p("barn_length_m", 40.0) / 2)
        self.h2s_ratio = p("h2s_per_nh3", 0.1)
        self.gust_deg = p("gust_deg", 5.0)
        sensor = p("sensor", "ideal")
        if sensor not in ("ideal", "real"):
            raise RuntimeError(f"sensor 는 ideal | real 중 하나 ({sensor!r})")
        real = sensor == "real"
        self.lag = {g: SensorLag(T90_S[g] if real else 0.0, RESOLUTION_PPM[g] if real else 0.0) for g in T90_S}

        self.rng = random.Random(p("seed", 1))
        self.shift = 0.0          # 바람 방향이 느리게 흔들리는 정도 deg
        self.drone = None
        self.t = 0.0
        g = np.random.default_rng(1)
        self.puffs = np.stack([g.random(PUFFS), g.normal(size=PUFFS), g.normal(size=PUFFS)], 1)

        self.create_subscription(DroneState, "/drone/state", self.on_drone, 10)
        self.pub = self.create_publisher(GasReading, "/odor/gas", 10)
        self.pub_health = self.create_publisher(DeviceHealth, f"/health/{self.device_id}", 10)
        self.pub_puffs = self.create_publisher(Marker, "/odor_viz/plume", 1)
        self.create_timer(1.0 / READ_HZ, self.publish)
        self.create_timer(10.0, self.publish_health)
        self.create_timer(0.2, self.publish_puffs)
        self.get_logger().info(f"plume_gas_node 시작 (가상 악취, 센서 {sensor}, 발생량 {self.plume.q:g} g/s)")

    def on_drone(self, msg: DroneState):
        self.drone = msg

    def publish(self):
        dt = 1.0 / READ_HZ
        self.t += dt
        a = math.exp(-dt / 20.0)
        self.shift = a * self.shift + math.sqrt(1 - a * a) * self.rng.gauss(0, self.gust_deg)
        ppm = 0.0
        if self.drone is not None and math.isfinite(self.drone.latitude):
            e, n = self.frame.to_enu(self.drone.latitude, self.drone.longitude)
            up = self.drone.altitude_rel if math.isfinite(self.drone.altitude_rel) else 0.0
            ppm = self.plume.nh3_ppm(e, n, up, self.shift) * math.exp(self.rng.gauss(0, 0.12))

        vals = fake_gas(20.0, self.rng)            # 악취 구름이 없는 시각의 배경값 (온습도, 기압 포함)
        nh3 = self.lag["nh3"].update(max(0.0, 0.05 + ppm + self.rng.gauss(0, 0.03)), dt)
        h2s = self.lag["h2s"].update(max(0.0, 0.005 + self.h2s_ratio * ppm + self.rng.gauss(0, 0.003)), dt)
        tvoc = float(round(vals["tvoc_ppb"] + 150.0 * ppm))
        vals.update(nh3_ppm=nh3, nh3_raw=nh3, h2s_ppm=h2s, h2s_raw=h2s, tvoc_ppb=tvoc,
                    eco2_ppm=float(round(400.0 + 0.8 * tvoc)), gas_resistance_ohm=60000.0 / (1.0 + 0.5 * ppm))
        m = GasReading()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = self.device_id
        for key, val in vals.items():
            setattr(m, key, val)
        self.pub.publish(m)

    def publish_health(self):
        h = DeviceHealth()
        h.header.stamp = self.get_clock().now().to_msg()
        h.header.frame_id = self.device_id
        h.state = DeviceHealth.STATE_OK
        h.firmware = f"plume_gas_node {__version__}"
        h.uptime_s = int(self.t)
        h.sensor_ok_mask = 0b11111
        h.supply_v = h.cpu_temp_c = float("nan")
        h.message = "simulated"
        self.pub_health.publish(h)

    def publish_puffs(self):
        if self.pub_puffs.get_subscription_count() == 0:
            return
        t = self.get_clock().now().nanoseconds * 1e-9
        m = Marker()
        m.header.frame_id = "map"
        m.ns, m.type, m.action = "plume", Marker.POINTS, Marker.ADD
        m.scale.x = m.scale.y = 0.9
        m.pose.orientation.w = 1.0
        d, c = downwind_axes(self.plume.wind_from + self.shift)
        for phase, ry, rz in self.puffs:
            x = ((phase + t * self.plume.u / PUFF_RANGE_M) % 1.0) * PUFF_RANGE_M
            sy, sz = sigmas(x + self.plume.x0, self.plume.stability)
            y, z = ry * sy, abs(self.plume.h + rz * sz)
            m.points.append(Point(x=self.plume.source[0] + x * d[0] + y * c[0],
                                  y=self.plume.source[1] + x * d[1] + y * c[1], z=z))
            m.colors.append(ColorRGBA(r=0.72, g=0.80, b=0.35, a=0.55 * (1.0 - x / PUFF_RANGE_M)))
        self.pub_puffs.publish(m)


def main():
    node_main.run(PlumeGasNode)


if __name__ == "__main__":
    main()
