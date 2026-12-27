"""
replay_node
-----------
csv_logger_node 가 남긴 비행 기록(odor_*.jsonl)을 다시 틀어 준다.

    odor_*.jsonl -> /odor/sample (기록된 간격대로), /drone/state (10 Hz, 샘플 사이는 직선으로 이음)

파라미터: file, speed (배속), loop
"""

import copy
import json
import math
import os
from datetime import datetime

from rclpy.node import Node

from odor_drone.odor_json import fill_msg
from odor_msgs.msg import DroneState, OdorSample

from . import node_main

LERP = ("latitude", "longitude", "altitude_msl", "altitude_rel", "roll_deg", "pitch_deg")
ANGLES = ("yaw_deg", "heading_deg")
MAX_GAP_S = 5.0        # 기록이 이보다 오래 비면 직선으로 잇지 않고 건너뛴다


def load(path):
    """[(초, 기록 dict)] 시간순. odor_sample 이 아닌 줄은 건너뛴다"""
    rows = []
    with open(os.path.expanduser(path), encoding="utf-8") as f:
        for line in f:
            if not line.strip():
                continue
            rec = json.loads(line)
            if rec.get("type") == "odor_sample":
                rows.append((datetime.fromisoformat(rec["stamp"].replace("Z", "+00:00")).timestamp(), rec))
    if not rows:
        raise RuntimeError(f"odor_sample 기록이 없다: {path}")
    rows.sort(key=lambda r: r[0])
    out, t, prev = [], 0.0, rows[0][0]
    for stamp, rec in rows:
        t += min(stamp - prev, MAX_GAP_S)
        prev = stamp
        out.append((t, rec))
    return out


def blend(a: DroneState, b: DroneState, k: float) -> DroneState:
    m = copy.deepcopy(a)
    for f in LERP:
        va, vb = getattr(a, f), getattr(b, f)
        if math.isfinite(va) and math.isfinite(vb):
            setattr(m, f, va + (vb - va) * k)
    for f in ANGLES:
        va, vb = getattr(a, f), getattr(b, f)
        if math.isfinite(va) and math.isfinite(vb):
            setattr(m, f, va + ((vb - va + 180.0) % 360.0 - 180.0) * k)     # 359 -> 1 도를 반대로 돌지 않게
    return m


class ReplayNode(Node):
    def __init__(self):
        super().__init__("replay_node")
        path = self.declare_parameter("file", "").value
        self.speed = float(self.declare_parameter("speed", 1.0).value)
        self.loop = bool(self.declare_parameter("loop", False).value)
        if not path or self.speed <= 0:
            raise RuntimeError("replay_node: file 은 필수, speed 는 0 보다 커야 한다")
        self.rows = [(t, fill_msg(OdorSample(), rec)) for t, rec in load(path)]
        self.pub_drone = self.create_publisher(DroneState, "/drone/state", 10)
        self.pub_sample = self.create_publisher(OdorSample, "/odor/sample", 10)
        self.t, self.i = 0.0, 0
        self.create_timer(0.1, self.tick)
        self.get_logger().info(f"replay_node 시작: {path}, 샘플 {len(self.rows)} 개, {self.rows[-1][0]:.0f} 초, {self.speed:g} 배속")

    def tick(self):
        if self.i >= len(self.rows):
            if not self.loop:
                return
            self.t, self.i = 0.0, 0
        now = self.get_clock().now().to_msg()
        while self.i < len(self.rows) and self.rows[self.i][0] <= self.t:
            s = copy.deepcopy(self.rows[self.i][1])
            s.header.stamp = s.gas.header.stamp = s.drone.header.stamp = now     # 화면 표시용으로 지금 시각을 붙인다
            self.pub_sample.publish(s)
            self.i += 1
            if self.i == len(self.rows):
                self.get_logger().info("재생 끝")
        j = min(max(self.i, 1), len(self.rows) - 1)
        (ta, a), (tb, b) = self.rows[j - 1], self.rows[j]
        k = min(1.0, max(0.0, (self.t - ta) / (tb - ta))) if tb > ta else 1.0
        d = blend(a.drone, b.drone, k)
        d.header.stamp = now
        self.pub_drone.publish(d)
        self.t += 0.1 * self.speed


def main():
    node_main.run(ReplayNode)


if __name__ == "__main__":
    main()
