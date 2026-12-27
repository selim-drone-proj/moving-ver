"""
fc_params.py - 실제 Pixhawk 에서 내려받은 .param 파일 중 시뮬레이터에 넣어도 되는 것만 고른다

Mission Planner 의 "Save to file"(이름,값) 과 MAVProxy 의 "param save"(이름 값) 형식을 모두 읽는다.

넣는 것: 속도, 고도, 복귀, 착륙, 안전장치처럼 "어떻게 날지" 를 정하는 값.
빼는 것: 센서 보정(INS_, COMPASS_), 포트(SERIAL, SR, MAV), 모터와 자세 제어 이득(MOT_, ATC_, PSC_).
        제어 이득은 실물 기체의 무게와 모터에 맞춘 값이라 가상 기체에 넣으면 오히려 틀린 결과가 나온다.
"""
from __future__ import annotations

import re

ALLOW = ("WPNAV_", "WP_", "RTL_", "LAND_", "LOIT_", "PILOT_", "CIRCLE_", "FENCE_", "FS_", "GUID_",
         "BATT_LOW_", "BATT_CRT_", "BATT_FS_", "BATT_CAPACITY", "ANGLE_MAX")


def parse(text: str) -> dict[str, float]:
    out = {}
    for n, line in enumerate(text.splitlines(), 1):
        line = line.split("#")[0].strip()
        if not line:
            continue
        parts = re.split(r"[,\s]+", line)
        if len(parts) >= 4 and parts[0].isdigit() and parts[1].isdigit():      # QGroundControl: 기체 부품 이름 값 형식
            parts = parts[2:4]
        try:
            out[parts[0].upper()] = float(parts[1])
        except (IndexError, ValueError):
            raise ValueError(f"{n} 번째 줄을 읽을 수 없다: {line!r}") from None
    return out


def for_sim(params: dict[str, float]) -> dict[str, float]:
    return {k: v for k, v in params.items() if k.startswith(ALLOW)}


def dump(params: dict[str, float]) -> str:
    return "".join(f"{k} {v:.9g}\n" for k, v in sorted(params.items()))
