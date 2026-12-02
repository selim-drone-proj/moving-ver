"""
ec_calib - 전기화학 센서 영점 재기 (gas_i2c_node 를 끈 상태에서)

깨끗한 공기에서 N 초 동안 NH3(A0-A3), H2S(A1-A3) 출력을 평균 내어 영점 µV 를 알려 준다.
--write 로 파라미터 파일의 nh3_zero_uv / h2s_zero_uv 줄을 고친다 (원본은 .bak 으로 남김).

    ros2 run odor_drone ec_calib --seconds 60
    ros2 run odor_drone ec_calib --seconds 60 --write ~/e220_tools/mob_01_real.yaml

증폭 보드 점검(조립 직후)에도 쓴다: 출력은 기준 2.5 V 에 대한 차동값이라 ±200 mV (멀티미터로 K12, L12 가
2.3 ~ 2.7 V) 안쪽이 정상. ±2 V 근처에 붙어 있으면 그 센서의 R, C 가 바뀐 것 (조립설명서 44, 막힐 때 보는 표).
"""
from __future__ import annotations

import argparse
import re
import shutil
import statistics
import sys
import time
from pathlib import Path

from .drivers.ads1115 import ADS1115
from .drivers.i2c_bus import SMBus2Bus
from .drivers.tca9548a import TCA9548A

PAIRS = (("nh3", "0-3"), ("h2s", "1-3"))


def measure(ads: ADS1115, seconds: float, period: float = 0.5, show=print) -> dict[str, tuple[float, float]]:
    vals = {k: [] for k, _ in PAIRS}
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        line = []
        for key, mux in PAIRS:
            uv = ads.read_uv(mux)
            vals[key].append(uv)
            line.append(f"{key.upper()} {uv:9.0f} µV")
        show("  ".join(line))
        time.sleep(period)
    return {k: (statistics.fmean(v), statistics.pstdev(v)) for k, v in vals.items() if v}


def write_zero(path: Path, zeros: dict[str, float]) -> None:
    text = path.read_text(encoding="utf-8")
    for key, uv in zeros.items():
        pat = re.compile(rf"^(\s*{key}_zero_uv:\s*)([-+0-9.eE]+)(.*)$", re.M)
        if not pat.search(text):
            raise SystemExit(f"{path} 에 {key}_zero_uv 줄이 없습니다")
        text = pat.sub(lambda m: f"{m.group(1)}{uv:.0f}{m.group(3)}", text, count=1)
    shutil.copy2(path, path.with_suffix(path.suffix + ".bak"))
    path.write_text(text, encoding="utf-8")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="전기화학 센서 영점 재기 (gas_i2c_node 를 끄고 실행)")
    ap.add_argument("--bus", type=int, default=1)
    ap.add_argument("--tca", type=lambda s: int(s, 0), default=0x70, help="TCA9548A 주소. -1 = 직결")
    ap.add_argument("--channel", type=int, default=5, help="ADS1115 가 붙은 TCA 채널")
    ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x48)
    ap.add_argument("--seconds", type=float, default=60.0)
    ap.add_argument("--write", type=Path, help="영점을 적을 파라미터 파일 (mob_01.yaml 형식)")
    a = ap.parse_args(argv)

    bus = SMBus2Bus(a.bus)
    try:
        target = TCA9548A(bus, a.tca).channel(a.channel) if a.tca >= 0 else bus
        ads = ADS1115(target, a.addr)
        print(ads.begin(), f"(채널 {a.channel})" if a.tca >= 0 else "(직결)")
        res = measure(ads, a.seconds)
    finally:
        bus.close()
    print()
    for key, (mean, sd) in res.items():
        print(f"{key}_zero_uv: {mean:.0f}    # 흔들림(표준편차) {sd:.0f} µV")
    if any(sd > 2000 for _, sd in res.values()):
        print("흔들림이 2 mV 넘음: 아직 안정되지 않았거나 배선 잡음. 영점으로 쓰지 말고 더 기다리세요", file=sys.stderr)
        return 1
    if a.write:
        write_zero(a.write.expanduser(), {k: m for k, (m, _) in res.items()})
        print(f"{a.write} 에 적었습니다 (원본 .bak)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
