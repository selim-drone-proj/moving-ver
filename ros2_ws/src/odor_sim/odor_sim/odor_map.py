"""
odor_map.py - 비행 중 모은 (위치, 농도) 를 격자 지도로 만든다

칸마다 가까운 샘플의 거리 역제곱 가중 평균 (IDW). 샘플에서 max_dist 보다 먼 칸은 비워 둔다.
"""
from __future__ import annotations

import numpy as np


class OdorMap:
    def __init__(self, cell_m: float = 5.0, max_dist_m: float = 15.0):
        self.cell, self.max_dist = float(cell_m), float(max_dist_m)
        self.pts: list[tuple[float, float, float]] = []

    def add(self, east: float, north: float, value: float):
        if np.isfinite([east, north, value]).all():
            self.pts.append((float(east), float(north), float(value)))

    def grid(self):
        """(칸 중심 (n, 2), 값 (n,)). 샘플이 없으면 빈 배열"""
        if not self.pts:
            return np.empty((0, 2)), np.empty(0)
        p = np.asarray(self.pts)
        lo = np.floor((p[:, :2].min(0) - self.max_dist) / self.cell)
        hi = np.ceil((p[:, :2].max(0) + self.max_dist) / self.cell)
        ex, ny = (np.arange(a, b) * self.cell + self.cell / 2 for a, b in zip(lo, hi))
        cells = np.stack(np.meshgrid(ex, ny), -1).reshape(-1, 2)
        d2 = ((cells[:, None, :] - p[None, :, :2]) ** 2).sum(-1)
        keep = d2.min(1) <= self.max_dist ** 2
        cells, d2 = cells[keep], d2[keep]
        w = np.where(d2 <= self.max_dist ** 2, 1.0 / (d2 + 1.0), 0.0)
        return cells, (w * p[:, 2]).sum(1) / w.sum(1)

    def peak(self):
        """농도가 가장 높은 칸 (E, N, 값). 없으면 None"""
        cells, v = self.grid()
        if not len(v):
            return None
        i = int(v.argmax())
        return float(cells[i, 0]), float(cells[i, 1]), float(v[i])
