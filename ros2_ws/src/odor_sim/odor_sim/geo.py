"""
geo.py - 위도, 경도 <-> 원점 기준 동쪽(E), 북쪽(N) 거리 m

RViz 는 위도, 경도를 못 그리므로 원점 근처를 평면으로 보고 m 로 바꾼다 (WGS84 곡률 반지름 사용).
수 km 안에서는 오차가 cm 수준이라 비행 구역 하나에는 충분하다.
"""
from __future__ import annotations

import math

A = 6378137.0                 # WGS84 장반경 m
E2 = 6.69437999014e-3         # 이심률 제곱


class LocalFrame:
    """원점 위도, 경도를 (0, 0) 으로 하는 지도 좌표. x = 동쪽, y = 북쪽"""

    def __init__(self, lat0: float, lon0: float):
        self.lat0, self.lon0 = float(lat0), float(lon0)
        s = math.sin(math.radians(lat0))
        w = 1.0 - E2 * s * s
        self.m_per_rad_lat = A * (1.0 - E2) / w ** 1.5
        self.m_per_rad_lon = A / math.sqrt(w) * math.cos(math.radians(lat0))

    def to_enu(self, lat: float, lon: float) -> tuple[float, float]:
        return (math.radians(lon - self.lon0) * self.m_per_rad_lon,
                math.radians(lat - self.lat0) * self.m_per_rad_lat)

    def to_lla(self, east: float, north: float) -> tuple[float, float]:
        return (self.lat0 + math.degrees(north / self.m_per_rad_lat),
                self.lon0 + math.degrees(east / self.m_per_rad_lon))


def downwind_axes(wind_from_deg: float) -> tuple[tuple[float, float], tuple[float, float]]:
    """바람이 '불어오는' 방위(북 0, 시계방향)를 받아 (풍하 방향, 그 왼쪽 방향) 단위벡터 (E, N)"""
    a = math.radians(wind_from_deg + 180.0)
    d = (math.sin(a), math.cos(a))
    return d, (-d[1], d[0])


def rotate_to_enu(origin: tuple[float, float], wind_from_deg: float, along: float, cross: float) -> tuple[float, float]:
    """발생원 기준 (풍하 거리, 옆 거리) -> 지도 좌표 (E, N)"""
    d, c = downwind_axes(wind_from_deg)
    return origin[0] + along * d[0] + cross * c[0], origin[1] + along * d[1] + cross * c[1]
