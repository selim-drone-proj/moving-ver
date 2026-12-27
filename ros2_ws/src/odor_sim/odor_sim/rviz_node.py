"""
rviz_node
---------
드론 상태와 악취 샘플을 RViz2 가 그릴 수 있는 형태로 바꾼다. 받기만 하고 드론에 명령은 보내지 않는다.
시뮬레이션, 실기체, 기록 재생 모두 같은 노드를 쓴다 (토픽이 같으므로).

구독: /drone/state, /odor/sample, /mavros/mission/waypoints (있으면 계획 경로), /sim/status (있으면)
발행: TF map -> octo_01, /odor_viz/{scene,plan,odor_map,samples,track,drone}

지도 좌표: x = 동쪽, y = 북쪽, z = 이륙 지점 기준 고도 (m). 원점은 origin_lat, origin_lon,
          0, 0 이면 처음 받은 위치 (실기체, 재생).
글자는 RViz 기본 글꼴에 한글이 없어 영어로 쓴다.
"""

import math

import numpy as np
from geometry_msgs.msg import Point, TransformStamped
from mavros_msgs.msg import WaypointList
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from tf2_ros import TransformBroadcaster
from visualization_msgs.msg import Marker, MarkerArray

from odor_msgs.msg import DroneState, GasReading, OdorSample

from . import node_main
from .geo import LocalFrame, downwind_axes
from .odor_map import OdorMap

LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
CMD_WAYPOINT = 16
# 농도 색: 낮음(남색) -> 높음(밝은 노랑). viridis 의 다섯 점
RAMP = np.array([[0.27, 0.00, 0.33], [0.23, 0.32, 0.55], [0.13, 0.57, 0.55], [0.37, 0.79, 0.38], [0.99, 0.91, 0.14]])


def ramp(value: float, vmax: float) -> ColorRGBA:
    x = min(1.0, max(0.0, value / vmax)) * (len(RAMP) - 1)
    i = min(int(x), len(RAMP) - 2)
    r, g, b = RAMP[i] + (RAMP[i + 1] - RAMP[i]) * (x - i)
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=1.0)


def rgba(r, g, b, a=1.0):
    return ColorRGBA(r=float(r), g=float(g), b=float(b), a=float(a))


def pt(x, y, z=0.0):
    return Point(x=float(x), y=float(y), z=float(z))


def quat(roll, pitch, yaw):
    """deg -> (x, y, z, w)"""
    cr, sr = math.cos(math.radians(roll) / 2), math.sin(math.radians(roll) / 2)
    cp, sp = math.cos(math.radians(pitch) / 2), math.sin(math.radians(pitch) / 2)
    cy, sy = math.cos(math.radians(yaw) / 2), math.sin(math.radians(yaw) / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def fmt(v, spec, unit=""):
    return f"{v:{spec}}{unit}" if math.isfinite(v) else "-"


class RvizNode(Node):
    def __init__(self):
        super().__init__("rviz_node")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        lat, lon = p("origin_lat", 0.0), p("origin_lon", 0.0)
        self.frame = LocalFrame(lat, lon) if (lat, lon) != (0.0, 0.0) else None
        self.barn = (p("barn_east_m", -50.0), p("barn_north_m", 60.0))
        self.barn_size = (p("barn_width_m", 14.0), p("barn_length_m", 40.0), p("barn_height_m", 6.0))
        self.wind_from, self.wind_mps = p("wind_from_deg", 270.0), p("wind_speed_mps", 3.0)
        self.show_barn = p("show_barn", False)
        self.vmax = p("color_max_ppm", 6.0)
        self.scale = p("drone_scale", 11.0)                 # 실제 약 1 m 라 그대로는 점으로 보인다
        self.map = OdorMap(p("map_cell_m", 5.0), p("map_max_dist_m", 15.0))

        self.drone, self.gas, self.plan = None, None, None
        self.track, self.samples = [], []
        self.tf = TransformBroadcaster(self)
        self.pubs = {k: self.create_publisher(MarkerArray, f"/odor_viz/{k}", LATCHED if k in ("scene", "plan") else 1)
                     for k in ("scene", "plan", "odor_map", "samples", "track", "drone")}
        self.create_subscription(DroneState, "/drone/state", self.on_drone, 10)
        self.create_subscription(OdorSample, "/odor/sample", self.on_sample, 10)
        self.create_subscription(WaypointList, "/mavros/mission/waypoints", self.on_plan,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                            reliability=ReliabilityPolicy.RELIABLE))
        self.create_timer(0.1, self.draw_drone)
        self.create_timer(1.0, self.draw_slow)
        self.draw_scene()
        self.get_logger().info("rviz_node 시작")

    # ---------- 콜백 ----------
    def where(self, d: DroneState):
        if not (math.isfinite(d.latitude) and math.isfinite(d.longitude)):
            return None
        if self.frame is None:
            self.frame = LocalFrame(d.latitude, d.longitude)
            self.get_logger().info(f"원점: 처음 받은 위치 {d.latitude:.6f}, {d.longitude:.6f}")
            self.draw_plan()
        e, n = self.frame.to_enu(d.latitude, d.longitude)
        return e, n, d.altitude_rel if math.isfinite(d.altitude_rel) else 0.0

    def on_drone(self, msg):
        self.drone = msg

    def on_sample(self, msg):
        self.gas = msg.gas
        pos = self.where(msg.drone)
        bad = GasReading.FLAG_WARMUP | GasReading.FLAG_NH3_INVALID
        if pos is None or not msg.drone.in_air or msg.gas.flags & bad or not math.isfinite(msg.gas.nh3_ppm):
            return
        self.samples.append((*pos, msg.gas.nh3_ppm))
        self.map.add(pos[0], pos[1], msg.gas.nh3_ppm)

    def on_plan(self, msg):
        self.plan = msg
        self.draw_plan()

    # ---------- 그리기 ----------
    def marker(self, ns, kind, i=0, scale=(1.0, 1.0, 1.0), color=None, pos=None, frame="map", text=""):
        m = Marker()
        m.header.frame_id = frame
        m.ns, m.id, m.type, m.action, m.text = ns, i, kind, Marker.ADD, text
        m.scale.x, m.scale.y, m.scale.z = (float(s) for s in scale)
        m.pose.orientation.w = 1.0
        m.color = color or rgba(1, 1, 1)
        if pos is not None:
            m.pose.position = pt(*pos)
        return m

    def text(self, ns, i, pos, size, s, color=None):
        return self.marker(ns, Marker.TEXT_VIEW_FACING, i, (0, 0, size), color or rgba(0.92, 0.94, 0.97), pos, text=s)

    def draw_scene(self):
        out = [self.marker("home", Marker.CYLINDER, 0, (6, 6, 0.1), rgba(0.95, 0.95, 0.95, 0.9), (0, 0, 0.05)),
               self.text("home", 1, (0, -7, 1), 4, "HOME")]
        if self.show_barn:
            (e, n), (w, ln, h) = self.barn, self.barn_size
            out += [self.marker("barn", Marker.CUBE, 0, (w, ln, h), rgba(0.62, 0.36, 0.27), (e, n, h / 2)),
                    self.text("barn", 1, (e, n, h + 5), 4.5, "BARN (virtual source)")]
            d, _ = downwind_axes(self.wind_from)
            a = self.marker("wind", Marker.ARROW, 0, (1.2, 3.0, 4.0), rgba(0.45, 0.75, 1.0))
            s = (e - 45 * d[0], n - 45 * d[1])
            a.points = [pt(*s, 4), pt(s[0] + 22 * d[0], s[1] + 22 * d[1], 4)]
            out += [a, self.text("wind", 1, (s[0] + 11 * d[0], s[1] + 11 * d[1], 10), 4,
                                 f"wind {self.wind_mps:g} m/s", rgba(0.6, 0.85, 1.0))]
        self.pubs["scene"].publish(MarkerArray(markers=out))

    def draw_plan(self):
        if self.plan is None or self.frame is None:
            return
        pts = [(*self.frame.to_enu(w.x_lat, w.y_long), w.z_alt) for w in self.plan.waypoints[1:]
               if w.command == CMD_WAYPOINT and (w.x_lat, w.y_long) != (0.0, 0.0)]
        clear = Marker(action=Marker.DELETEALL)
        out = [clear]
        if len(pts) > 1:
            line = self.marker("plan", Marker.LINE_STRIP, 0, (0.5, 0, 0), rgba(1.0, 1.0, 1.0, 0.45))
            line.points = [pt(q[0], q[1], q[2] - 0.8) for q in pts]      # 비행 궤적과 겹쳐 깜박이지 않게 조금 아래
            dots = self.marker("plan", Marker.SPHERE_LIST, 1, (2, 2, 2), rgba(1.0, 1.0, 1.0, 0.8))
            dots.points = line.points
            out += [line, dots]
            out += [self.text("plan", 10 + i, (q[0], q[1], q[2] + 4), 3.5, str(i + 1)) for i, q in enumerate(pts)]
        self.pubs["plan"].publish(MarkerArray(markers=out))

    def draw_slow(self):
        cells, vals = self.map.grid()
        if len(vals):
            m = self.marker("odor_map", Marker.CUBE_LIST, 0, (self.map.cell, self.map.cell, 0.1), pos=(0, 0, 0.1))
            m.points = [pt(*c) for c in cells]
            m.colors = [ramp(v, self.vmax) for v in vals]      # 투명하게 하면 연기 입자를 가릴 때가 있다
            out = [m]
            x0, y0 = cells[:, 0].min(), cells[:, 1].min() - 14           # 범례: 지도 바로 남쪽
            bar = self.marker("legend", Marker.CUBE_LIST, 0, (5, 5, 0.1), pos=(0, 0, 0.1))
            for i in range(11):
                bar.points.append(pt(x0 + 2.5 + 5 * i, y0))
                bar.colors.append(ramp(i, 10))
            i_max = int(vals.argmax())
            e, n = cells[i_max]
            out += [bar, self.text("legend", 1, (x0 + 2.5, y0 - 7, 1), 4, "0"),
                    self.text("legend", 2, (x0 + 52.5, y0 - 7, 1), 4, f"{self.vmax:g}+"),
                    self.text("legend", 3, (x0 + 27.5, y0 - 7, 1), 4, "NH3 ppm"),
                    self.text("peak", 0, (e, n, 5), 4.5, f"max {vals[i_max]:.1f} ppm", rgba(1.0, 0.95, 0.4)),
                    self.marker("peak", Marker.CYLINDER, 1, (3, 3, 0.6), rgba(1.0, 0.35, 0.25), (e, n, 0.5))]
            self.pubs["odor_map"].publish(MarkerArray(markers=out))
        if self.samples:
            s = self.marker("samples", Marker.SPHERE_LIST, 0, (2.2, 2.2, 2.2))
            s.points = [pt(*q[:3]) for q in self.samples]
            s.colors = [ramp(q[3], self.vmax) for q in self.samples]
            self.pubs["samples"].publish(MarkerArray(markers=[s]))
        if len(self.track) > 1:
            t = self.marker("track", Marker.LINE_STRIP, 0, (0.7, 0, 0), rgba(0.35, 0.8, 1.0, 0.9))
            t.points = [pt(*q) for q in self.track]
            self.pubs["track"].publish(MarkerArray(markers=[t]))

    def draw_drone(self):
        d = self.drone
        pos = self.where(d) if d is not None else None
        if pos is None:
            return
        if d.in_air and (not self.track or math.dist(self.track[-1], pos) > 0.5):
            self.track.append(pos)
        angles = [a if math.isfinite(a) else 0.0 for a in (d.roll_deg, d.pitch_deg, d.yaw_deg)]
        q = quat(*angles)
        name = d.header.frame_id or "octo_01"
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id, tf.child_frame_id = "map", name
        tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = pos
        (tf.transform.rotation.x, tf.transform.rotation.y,
         tf.transform.rotation.z, tf.transform.rotation.w) = q
        self.tf.sendTransform(tf)

        r = 0.5 * self.scale
        body = self.marker("drone", Marker.CYLINDER, 0, (0.6 * r, 0.6 * r, 0.25 * r), rgba(0.95, 0.62, 0.15))
        arms = self.marker("drone", Marker.LINE_LIST, 1, (0.08 * r, 0, 0), rgba(0.75, 0.78, 0.82))
        rotors = [self.marker("drone", Marker.CYLINDER, 2 + i, (0.62 * r, 0.62 * r, 0.04 * r),
                              rgba(1.0, 0.45, 0.2, 0.9) if i in (0, 7) else rgba(0.90, 0.93, 0.97, 0.95)) for i in range(8)]
        for i, m in enumerate(rotors):               # 앞쪽 두 로터만 주황색 (기수 방향)
            a = math.radians(22.5 + 45 * i)
            v = (r * math.cos(a), r * math.sin(a), 0.12 * r)
            arms.points += [pt(0, 0, 0), pt(v[0], v[1], 0)]
            m.pose.position = pt(*self.rotate(q, v, pos))
        for m in (body, arms, *rotors):
            if m.type != Marker.CYLINDER or m is body:
                m.pose.position = pt(*pos)
            m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
        drop = self.marker("drop", Marker.LINE_LIST, 0, (0.25, 0, 0), rgba(1, 1, 1, 0.5))
        drop.points = [pt(*pos), pt(pos[0], pos[1], 0)]

        g = self.gas
        sim = g is not None and g.flags & GasReading.FLAG_SIMULATED
        lines = [f"{'[SIMULATION] ' if sim else ''}{d.mode or '-'}{'' if d.armed else ' (disarmed)'}",
                 f"alt {fmt(d.altitude_rel, '.1f', ' m')}  {fmt(d.ground_speed_mps, '.1f', ' m/s')}"]
        if g is not None:
            lines.append(f"NH3 {fmt(g.nh3_ppm, '.1f')}  H2S {fmt(g.h2s_ppm, '.2f', ' ppm')}")
        if math.isfinite(d.battery_voltage) and d.battery_voltage > 0:
            pct = f"  {d.battery_percent:.0f} %" if d.battery_percent >= 0 else ""
            lines.append(f"{d.battery_voltage:.1f} V{pct}")
        label = self.text("label", 0, (pos[0], pos[1], pos[2] + 17), 4.6, "\n".join(lines))
        self.pubs["drone"].publish(MarkerArray(markers=[body, arms, *rotors, drop, label]))

    @staticmethod
    def rotate(q, v, origin):
        x, y, z, w = q
        u, v = np.array([x, y, z]), np.array(v)
        return origin + v + 2.0 * np.cross(u, np.cross(u, v) + w * v)


def main():
    node_main.run(RvizNode)


if __name__ == "__main__":
    main()
