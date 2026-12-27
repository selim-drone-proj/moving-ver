"""
mission_node  (시뮬레이터 전용)
------------
가상 Pixhawk(ArduPilot SITL)로 자율비행을 한 번 수행한다.

    이륙 -> 축사 풍하 쪽 격자 비행 (AUTO) -> [inspect_peak: 농도가 가장 높았던 곳 재방문 (GUIDED)] -> 복귀, 착륙 (RTL)

경로는 이 노드가 정하고, 실제로 나는 것은 비행 컨트롤러다. mavros 의 서비스만 쓰므로 실기체와 같은 길로 명령이 간다.

안전장치: 이 노드는 시동을 걸고 이륙시킨다. 실기체에 붙은 채로 실행되면 안 되므로
  1) FC 에 SITL 에만 있는 파라미터(SIM_SPEEDUP)가 있는지 확인하고, 없으면 아무 명령도 보내지 않고 끝낸다.
  2) /mavros/state 를 내는 곳이 둘 이상이면(다른 드론이 같은 네트워크에 있음) 끝낸다.
  3) 비행 중 사람이 모드를 바꾸면 자동 진행을 멈추고 손을 뗀다.
"""

import math
import threading
import time

import rclpy
from mavros_msgs.msg import GlobalPositionTarget, State, Waypoint, WaypointReached
from mavros_msgs.srv import CommandBool, CommandLong, SetMode, WaypointPush
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from odor_msgs.msg import DroneState, OdorSample

from .geo import LocalFrame
from .odor_map import OdorMap
from .survey import lawnmower, path_length

CMD_WAYPOINT, CMD_RTL, CMD_TAKEOFF, CMD_SPEED, CMD_MISSION_START = 16, 20, 22, 178, 300
FRAME_GLOBAL, FRAME_REL_ALT = 0, 3
ARRIVE_M = 3.0
MODE_GRACE_S = 5.0        # 모드를 바꾼 뒤 이 시간 동안은 다른 모드가 보여도 기다린다


class Abort(Exception):
    pass


def build_mission(points_ll, alt_m, speed_mps, rtl_at_end):
    """[(위도, 경도)] -> mavros Waypoint 목록. 0 번은 ArduPilot 이 홈으로 쓰는 자리"""
    def wp(cmd, lat=0.0, lon=0.0, alt=0.0, frame=FRAME_REL_ALT, p1=0.0, p2=0.0):
        return Waypoint(frame=frame, command=cmd, is_current=False, autocontinue=True,
                        param1=float(p1), param2=float(p2), x_lat=float(lat), y_long=float(lon), z_alt=float(alt))

    items = [wp(CMD_WAYPOINT, *points_ll[0], 0.0, FRAME_GLOBAL), wp(CMD_TAKEOFF, alt=alt_m),
             wp(CMD_SPEED, p1=1, p2=speed_mps)]
    items += [wp(CMD_WAYPOINT, lat, lon, alt_m) for lat, lon in points_ll]
    if rtl_at_end:
        items.append(wp(CMD_RTL))
    items[1].is_current = True
    return items


class MissionNode(Node):
    def __init__(self):
        super().__init__("mission_node")
        p = lambda name, default: self.declare_parameter(name, default).value  # noqa: E731
        self.frame = LocalFrame(p("origin_lat", 35.8242), p("origin_lon", 127.1480))
        barn = (p("barn_east_m", -50.0), p("barn_north_m", 60.0))
        self.alt = p("survey_alt_m", 15.0)
        self.speed = p("survey_speed_mps", 5.0)
        self.inspect = p("inspect_peak", False)
        self.hover_s = p("inspect_hover_s", 15.0)
        self.points = lawnmower(barn, p("wind_from_deg", 270.0), p("survey_start_m", 20.0),
                                p("survey_length_m", 120.0), p("survey_half_width_m", 45.0), p("survey_spacing_m", 20.0))

        self.fc = State()
        self.drone = None
        self.reached = -1
        self.want_mode, self.want_since = None, 0.0
        self.samples = OdorMap(p("map_cell_m", 5.0), p("map_max_dist_m", 15.0))
        self.surveying = False
        self.sim_check_s = 60.0

        self.create_subscription(State, "/mavros/state", self.on_fc, qos_profile_sensor_data)
        self.create_subscription(WaypointReached, "/mavros/mission/reached", self.on_reached, qos_profile_sensor_data)
        self.create_subscription(DroneState, "/drone/state", self.on_drone, 10)
        self.create_subscription(OdorSample, "/odor/sample", self.on_sample, 10)
        self.pub_status = self.create_publisher(
            String, "/sim/status", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_mark = self.create_publisher(
            MarkerArray, "/odor_viz/target", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub_target = self.create_publisher(GlobalPositionTarget, "/mavros/setpoint_raw/global", 10)
        self.srv_param = self.create_client(GetParameters, "/mavros/param/get_parameters")
        self.srv_push = self.create_client(WaypointPush, "/mavros/mission/push")
        self.srv_mode = self.create_client(SetMode, "/mavros/set_mode")
        self.srv_arm = self.create_client(CommandBool, "/mavros/cmd/arming")
        self.srv_cmd = self.create_client(CommandLong, "/mavros/cmd/command")

    # ---------- 콜백 ----------
    def on_fc(self, msg):
        self.fc = msg

    def on_reached(self, msg):
        self.reached = max(self.reached, msg.wp_seq)

    def on_drone(self, msg):
        self.drone = msg

    def on_sample(self, msg):
        if self.surveying and msg.drone.in_air:
            self.samples.add(*self.frame.to_enu(msg.drone.latitude, msg.drone.longitude), msg.gas.nh3_ppm)

    # ---------- 도우미 (모두 별도 스레드에서 부른다) ----------
    def say(self, text):
        self.get_logger().info(text)
        self.pub_status.publish(String(data=text))

    def wait(self, cond, timeout, what):
        end = time.monotonic() + timeout
        while not cond():
            if not rclpy.ok():
                raise ExternalShutdownException()
            self.check_mode()
            if time.monotonic() > end:
                raise Abort(f"{timeout:.0f} 초 안에 끝나지 않음: {what}")
            time.sleep(0.05)

    def check_mode(self):
        if (self.want_mode and self.fc.armed and self.fc.mode != self.want_mode
                and time.monotonic() - self.want_since > MODE_GRACE_S):
            got, self.want_mode = self.fc.mode, None
            raise Abort(f"비행 모드가 밖에서 {got} 로 바뀜. 자동 진행을 멈추고 넘겨줌")

    def call(self, client, request, timeout=15.0):
        if not client.wait_for_service(timeout):
            raise Abort(f"서비스 없음: {client.srv_name}")
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done():
            if not rclpy.ok():
                raise ExternalShutdownException()
            if time.monotonic() > end:
                raise Abort(f"응답 없음: {client.srv_name}")
            time.sleep(0.02)
        return future.result()

    def set_mode(self, mode):
        self.want_mode, self.want_since = mode, time.monotonic()
        for _ in range(5):
            self.call(self.srv_mode, SetMode.Request(custom_mode=mode))
            end = time.monotonic() + 2.0
            while time.monotonic() < end:
                if self.fc.mode == mode:
                    return
                time.sleep(0.05)
        self.want_mode = None
        raise Abort(f"{mode} 모드로 바뀌지 않음")

    def require_simulator(self):
        self.wait(lambda: self.fc.connected, 60, "FC 연결")
        end = time.monotonic() + self.sim_check_s
        while time.monotonic() < end:           # mavros 가 파라미터를 다 받을 때까지 기다린다
            if self.count_publishers("/mavros/state") > 1:
                raise Abort("/mavros/state 가 둘 이상 보임. 다른 드론이 같은 네트워크에 있어 비행하지 않음")
            r = self.call(self.srv_param, GetParameters.Request(names=["SIM_SPEEDUP"]))
            if r.values and r.values[0].type != ParameterType.PARAMETER_NOT_SET:
                return
            time.sleep(1.0)
        raise Abort("SIM_SPEEDUP 파라미터가 없음. 시뮬레이터가 아닌 실제 FC 로 보고 비행하지 않음")

    # ---------- 비행 ----------
    def fly(self):
        self.say("시뮬레이터 확인 중")
        self.require_simulator()
        self.wait(lambda: self.drone is not None and math.isfinite(self.drone.latitude), 60, "GPS 위치")

        lls = [self.frame.to_lla(*pt) for pt in self.points]
        items = build_mission(lls, self.alt, self.speed, rtl_at_end=not self.inspect)
        last_wp = 2 + len(lls)
        r = self.call(self.srv_push, WaypointPush.Request(start_index=0, waypoints=items))
        if not r.success or r.wp_transfered != len(items):
            raise Abort(f"미션 전송 실패 ({r.wp_transfered}/{len(items)})")
        length = path_length([(0.0, 0.0)] + self.points)
        self.say(f"미션 전송: 경유점 {len(lls)} 개, {length:.0f} m, 고도 {self.alt:g} m, {self.speed:g} m/s")

        self.set_mode("GUIDED")
        end = time.monotonic() + 90
        while not self.fc.armed:                # 자세 추정(EKF)이 안정될 때까지 FC 가 거절할 수 있다
            if time.monotonic() > end:
                raise Abort("시동이 걸리지 않음. mavros 로그의 PreArm 메시지 확인")
            self.call(self.srv_arm, CommandBool.Request(value=True))
            time.sleep(1.5)
        self.say("시동, 이륙")
        self.set_mode("AUTO")
        r = self.call(self.srv_cmd, CommandLong.Request(command=CMD_MISSION_START))
        if not r.success:
            raise Abort("미션 시작 거절됨")
        self.wait(lambda: self.reached >= 1, 60, "이륙")

        self.surveying = True
        budget = 60 + 3 * length / self.speed
        for i in range(len(lls)):
            self.say(f"격자 비행 {i + 1}/{len(lls)}")
            self.wait(lambda: self.reached >= 3 + i, budget, f"경유점 {i + 1}")
        assert self.reached >= last_wp
        self.surveying = False
        peak = self.samples.peak()
        if peak:
            self.say(f"가장 높은 곳: 동 {peak[0]:.0f} m, 북 {peak[1]:.0f} m, NH3 {peak[2]:.1f} ppm")

        if self.inspect and peak:
            self.revisit(peak)
        if self.inspect:
            self.set_mode("RTL")
        else:
            self.want_mode = None               # 미션 마지막 항목이 RTL 이라 모드는 FC 가 바꾼다
        self.say("복귀")
        self.wait(lambda: not self.fc.armed, 240, "착륙")
        self.want_mode = None
        self.say("착륙 완료")

    def revisit(self, peak):
        lat, lon = self.frame.to_lla(peak[0], peak[1])
        self.set_mode("GUIDED")
        self.say("농도가 가장 높은 곳으로 이동")
        self.mark_target(peak)
        t = GlobalPositionTarget()
        t.coordinate_frame = GlobalPositionTarget.FRAME_GLOBAL_REL_ALT
        t.type_mask = (GlobalPositionTarget.IGNORE_VX | GlobalPositionTarget.IGNORE_VY | GlobalPositionTarget.IGNORE_VZ
                       | GlobalPositionTarget.IGNORE_AFX | GlobalPositionTarget.IGNORE_AFY | GlobalPositionTarget.IGNORE_AFZ
                       | GlobalPositionTarget.IGNORE_YAW | GlobalPositionTarget.IGNORE_YAW_RATE)
        t.latitude, t.longitude, t.altitude = lat, lon, float(self.alt)

        def near():
            t.header.stamp = self.get_clock().now().to_msg()
            self.pub_target.publish(t)
            time.sleep(0.2)
            return math.dist(self.frame.to_enu(self.drone.latitude, self.drone.longitude), peak[:2]) < ARRIVE_M

        self.wait(near, 120, "농도 최고점 도착")
        self.say(f"제자리에서 {self.hover_s:g} 초 측정")
        end = time.monotonic() + self.hover_s
        self.wait(lambda: time.monotonic() > end, self.hover_s + 5, "제자리 측정")

    def mark_target(self, peak):
        """RViz 에 재방문 지점 표시 (격자 비행만으로 정한 자리. 지도의 max 는 그 뒤에도 계속 바뀐다)"""
        ring = Marker(ns="target", id=0, type=Marker.CYLINDER, color=ColorRGBA(r=1.0, g=0.3, b=0.8, a=0.45))
        text = Marker(ns="target", id=1, type=Marker.TEXT_VIEW_FACING, color=ColorRGBA(r=1.0, g=0.6, b=0.9, a=1.0),
                      text="RE-CHECK POINT")
        for m, z in ((ring, self.alt / 2), (text, 4.0)):
            m.header.frame_id = "map"
            m.pose.orientation.w = 1.0
            m.pose.position.x, m.pose.position.y, m.pose.position.z = peak[0], peak[1], z
        ring.scale.x, ring.scale.y, ring.scale.z = 2.0, 2.0, float(self.alt)
        text.pose.position.y -= 9.0
        text.scale.z = 4.5
        self.pub_mark.publish(MarkerArray(markers=[ring, text]))

    def run(self):
        try:
            self.fly()
        except Abort as e:
            self.get_logger().error(str(e))
            self.pub_status.publish(String(data=f"중단: {e}"))
            if self.want_mode and self.fc.armed:        # 우리가 조종하던 중이면 복귀시킨다
                try:
                    self.set_mode("RTL")
                except Abort as e2:
                    self.get_logger().error(str(e2))
        except ExternalShutdownException:
            pass


def main():
    rclpy.init()
    node = MissionNode()
    worker = threading.Thread(target=node.run, daemon=True)
    worker.start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()
        worker.join(timeout=2.0)


if __name__ == "__main__":
    main()
