"""
plume.py - 가상 악취 분포 (가우시안 플룸)와 센서 응답

축사에서 나온 암모니아가 바람을 타고 퍼지는 정상 상태 농도를 계산한다.
확산 폭은 Briggs 의 농촌 지역 식(대기 안정도 A~F), 지면 반사 포함.
화면 시연과 비행 로직 시험용이다. 실제 현장 농도 예측에 쓰지 말 것.
"""
from __future__ import annotations

import math

from .geo import downwind_axes

MOLAR_L = 24.45       # 25 도, 1 기압에서 기체 1 mol 의 부피 L
M_NH3 = 17.031        # g/mol
LN10 = math.log(10.0)

# 센서 사양 (DFRobot 위키, 응답시간 T90 초, 분해능 ppm)
T90_S = {"nh3": 150.0, "h2s": 30.0}       # SEN0469, SEN0467
RESOLUTION_PPM = {"nh3": 1.0, "h2s": 1.0}

# Briggs(1973) 농촌 지역: sigma = a x (1 + b x)^p
_SY = {"A": 0.22, "B": 0.16, "C": 0.11, "D": 0.08, "E": 0.06, "F": 0.04}
_SZ = {"A": (0.20, 0.0, 1.0), "B": (0.12, 0.0, 1.0), "C": (0.08, 0.0002, -0.5),
       "D": (0.06, 0.0015, -0.5), "E": (0.03, 0.0003, -1.0), "F": (0.016, 0.0003, -1.0)}


def sigmas(x: float, stability: str) -> tuple[float, float]:
    """풍하 거리 x m 에서 옆, 위아래 확산 폭 m"""
    a, b, p = _SZ[stability]
    return _SY[stability] * x / math.sqrt(1.0 + 0.0001 * x), a * x * (1.0 + b * x) ** p


class Plume:
    def __init__(self, source_en=(0.0, 0.0), height_m=5.0, nh3_gps=13.0, wind_from_deg=270.0,
                 wind_mps=3.0, stability="B", source_width_m=20.0):
        if stability not in _SY:
            raise ValueError(f"stability 는 {list(_SY)} 중 하나 ({stability!r})")
        self.source, self.h, self.q = tuple(source_en), float(height_m), float(nh3_gps)
        self.wind_from, self.u, self.stability = float(wind_from_deg), max(0.5, float(wind_mps)), stability
        # 축사는 점이 아니라 폭이 있다. 처음 폭이 폭/4.3 이 되도록 발생원을 풍상 쪽으로 물린다 (가상 점원)
        self.x0 = source_width_m / 4.3 / _SY[stability]

    def nh3_ppm(self, east: float, north: float, up: float, wind_shift_deg: float = 0.0) -> float:
        d, c = downwind_axes(self.wind_from + wind_shift_deg)
        de, dn = east - self.source[0], north - self.source[1]
        x, y = de * d[0] + dn * d[1], de * c[0] + dn * c[1]
        if x <= 0.0:
            return 0.0
        sy, sz = sigmas(x + self.x0, self.stability)
        z = max(0.0, up)
        gm3 = (self.q / (2.0 * math.pi * self.u * sy * sz) * math.exp(-0.5 * (y / sy) ** 2)
               * (math.exp(-0.5 * ((z - self.h) / sz) ** 2) + math.exp(-0.5 * ((z + self.h) / sz) ** 2)))
        return gm3 * 1000.0 * MOLAR_L / M_NH3        # g/m3 -> mg/m3 -> ppm


class SensorLag:
    """1차 지연 + 분해능. t90 이 0 이면 바로 따라간다"""

    def __init__(self, t90_s: float = 0.0, resolution: float = 0.0):
        self.tau, self.res, self.y = t90_s / LN10, resolution, None

    def update(self, x: float, dt: float) -> float:
        if self.y is None or self.tau <= 0.0:
            self.y = x
        else:
            self.y += (x - self.y) * (1.0 - math.exp(-dt / self.tau))
        return round(self.y / self.res) * self.res if self.res > 0.0 else self.y
