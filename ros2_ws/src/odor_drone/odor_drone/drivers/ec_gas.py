"""
ec_gas.py - 전기화학 셀 (ME3-NH3, SPEC 110-303 H2S) + 증폭 보드 + ADS1115

고정형 관측소와 같은 회로, 같은 계산 (stable-ver firmware/fix_station/station_logic.h ec_ppm):
    전류(nA) = 극성 * (출력 µV - 영점 µV) * 1000 / Rf(Ω)
    ppm      = 전류(nA) / 감도(nA/ppm)
    감도가 0 이하(아직 라벨 값 안 넣음)이거나 ppm > 상한 * 1.2 (회로 포화) 이면 ppm = NaN

GravityGas 와 같은 모양(begin, read)이라 GasReader 에 그대로 꽂힌다.
read() 의 raw 는 출력 µV (영점 보정 전) -> GasReading.nh3_raw / h2s_raw (규격 v0.2 의 '증폭 회로 출력')
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .ads1115 import ADS1115
from .dfrobot_gas import GasValue

NAN = float("nan")


@dataclass
class EcCal:
    rf_ohm: float = 100000.0
    sens_na_per_ppm: float = 0.0     # 0 이하 = 아직 모름 -> ppm NaN
    polarity: int = 1                # 가스를 댔을 때 값이 내려가면 -1
    zero_uv: float = 0.0             # 깨끗한 공기에서의 출력 µV (A?-A3 차동)
    max_ppm: float = 100.0


def ec_current_na(cal: EcCal, uv: float) -> float:
    return cal.polarity * (uv - cal.zero_uv) * 1000.0 / cal.rf_ohm


def ec_ppm(cal: EcCal, uv: float) -> float:
    if math.isnan(uv) or not cal.sens_na_per_ppm > 0.0:
        return NAN
    ppm = ec_current_na(cal, uv) / cal.sens_na_per_ppm
    if ppm > cal.max_ppm * 1.2:
        return NAN
    return ppm


class EcGas:
    def __init__(self, ads: ADS1115, mux: str, gas: str, cal: EcCal):
        self.ads = ads
        self.mux = mux
        self.gas = gas
        self.cal = cal

    def begin(self) -> str:
        info = self.ads.begin()
        self.ads.read_uv(self.mux)           # 한 번 읽혀야 연결된 것으로
        return f"{self.gas} {info} A{self.mux}"

    def read(self) -> GasValue:
        uv = self.ads.read_uv(self.mux)
        return GasValue(ec_ppm(self.cal, uv), self.gas, raw=uv)

    def read_temp_c(self) -> float:
        return NAN                           # 보드 온도 센서 없음 (temp_comp 는 쓰지 않음)
