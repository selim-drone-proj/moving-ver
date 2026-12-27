"""
survey.py - 격자(지그재그) 비행 경로 만들기

축사 풍하 쪽 직사각형을 바람에 수직인 줄로 훑는다. 줄마다 악취 기류를 가로지르게 된다.
"""
from __future__ import annotations

import math

from .geo import rotate_to_enu


def lawnmower(source_en, wind_from_deg, start_m, length_m, half_width_m, spacing_m, near=(0.0, 0.0)):
    """지도 좌표 (E, N) 경유점 목록. near(이륙 지점)에서 가까운 끝부터 시작한다"""
    if min(length_m, half_width_m, spacing_m) <= 0:
        raise ValueError("length_m, half_width_m, spacing_m 은 0 보다 커야 한다")
    n = int(math.ceil(length_m / spacing_m)) + 1                 # 양 끝 줄을 포함하고 간격은 spacing 이하
    alongs = [start_m + length_m * i / (n - 1) for i in range(n)]
    best = None
    for rows in (alongs, alongs[::-1]):
        for side in (1.0, -1.0):
            pts, s = [], side
            for a in rows:
                pts += [rotate_to_enu(source_en, wind_from_deg, a, s * half_width_m),
                        rotate_to_enu(source_en, wind_from_deg, a, -s * half_width_m)]
                s = -s
            d = math.dist(pts[0], near)
            if best is None or d < best[0] - 1e-9:
                best = (d, pts)
    return best[1]


def path_length(points) -> float:
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))
