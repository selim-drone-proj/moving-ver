"""전기화학 셀 + 증폭 보드 + ADS1115 (drivers/ads1115.py, ec_gas.py) 와 GasReader 연동 시험"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from odor_drone import gas_reader as gr  # noqa: E402
from odor_drone.drivers.ads1115 import ADS1115, config_word  # noqa: E402
from odor_drone.drivers.ec_gas import EcCal, EcGas, ec_ppm  # noqa: E402
from odor_drone.drivers.fakes import FakeADS1115, FakeMuxBus  # noqa: E402
from odor_drone.drivers.tca9548a import TCA9548A  # noqa: E402


def no_sleep(_):
    pass


def test_config_word_matches_firmware_settings():
    # A0-A3 차동, ±2.048 V, single-shot, 128 SPS, 비교기 끔 (Adafruit ADS1X15 GAIN_TWO 와 같은 비트)
    assert config_word("0-3") == 0b1_001_010_1_100_0_0_0_11
    assert config_word("1-3") == 0b1_010_010_1_100_0_0_0_11


def test_ads_reads_differential_through_mux():
    bus = FakeMuxBus()
    dev = bus.attach_ch(5, 0x48, FakeADS1115({"0-3": 12345.0, "1-3": -2000.0}))
    ads = ADS1115(TCA9548A(bus).channel(5), sleep=no_sleep)
    assert ads.begin() == "ADS1115 0x48"
    assert ads.read_uv("0-3") == pytest.approx(12345.0, abs=62.5)   # 1 LSB = 62.5 µV
    assert ads.read_uv("1-3") == pytest.approx(-2000.0, abs=62.5)
    assert dev.writes[-1] == config_word("1-3")


def test_ec_ppm_same_as_firmware():
    cal = EcCal(rf_ohm=100000.0, sens_na_per_ppm=200.0, polarity=1, zero_uv=1000.0, max_ppm=50.0)
    # 1 ppm -> 200 nA -> 200 nA * 100 kΩ = 20 mV
    assert ec_ppm(cal, 1000.0 + 20000.0) == pytest.approx(1.0)
    assert ec_ppm(cal, 1000.0) == pytest.approx(0.0)
    assert ec_ppm(EcCal(sens_na_per_ppm=200.0, polarity=-1, zero_uv=0.0), -20000.0) == pytest.approx(1.0)
    assert math.isnan(ec_ppm(EcCal(sens_na_per_ppm=0.0), 20000.0))          # 감도 미입력
    assert math.isnan(ec_ppm(cal, 1000.0 + 61 * 20000.0))                   # 50 * 1.2 초과 = 포화
    assert ec_ppm(cal, 1000.0 + 59 * 20000.0) == pytest.approx(59.0)


def make_reader(nh3_uv, h2s_uv, nh3_sens=30.0):
    bus = FakeMuxBus()
    dev = bus.attach_ch(5, 0x48, FakeADS1115({"0-3": nh3_uv, "1-3": h2s_uv}))
    ads = ADS1115(TCA9548A(bus).channel(5), sleep=no_sleep)
    nh3 = EcGas(ads, "0-3", "NH3", EcCal(sens_na_per_ppm=nh3_sens, zero_uv=500.0, max_ppm=100.0))
    h2s = EcGas(ads, "1-3", "H2S", EcCal(sens_na_per_ppm=200.0, zero_uv=-300.0, max_ppm=50.0))
    t = [0.0]
    r = gr.GasReader(nh3=nh3, h2s=h2s, cfg=gr.ReaderConfig(warmup_s=600.0), clock=lambda: t[0],
                     clock_synced=lambda: True, log=lambda m: None)
    return r, dev, t


def test_reader_with_ec_sensors():
    # NH3 2 ppm: 2 * 30 nA * 100 kΩ = 6 mV, H2S 0.5 ppm: 0.5 * 200 * 100k = 10 mV
    r, _, t = make_reader(500.0 + 6000.0, -300.0 + 10000.0)
    assert r.begin() & (gr.OK_NH3 | gr.OK_H2S) == gr.OK_NH3 | gr.OK_H2S
    out = r.read()
    assert out["flags"] & gr.FLAG_WARMUP                      # 600 초 예열
    t[0] = 601.0
    out = r.read()
    assert out["nh3_ppm"] == pytest.approx(2.0, abs=0.01) and out["h2s_ppm"] == pytest.approx(0.5, abs=0.002)
    assert out["nh3_raw"] == pytest.approx(6500.0, abs=62.5)  # raw = 영점 보정 전 출력 µV
    assert not out["flags"] & (gr.FLAG_NH3_INVALID | gr.FLAG_H2S_INVALID | gr.FLAG_WARMUP)


def test_unknown_sensitivity_gives_nan_and_invalid_flag_but_keeps_raw():
    r, _, t = make_reader(6500.0, 0.0, nh3_sens=0.0)
    r.begin()
    t[0] = 601.0
    out = r.read()
    assert math.isnan(out["nh3_ppm"]) and out["flags"] & gr.FLAG_NH3_INVALID
    assert out["nh3_raw"] == pytest.approx(6500.0, abs=62.5)
    assert not out["flags"] & gr.FLAG_H2S_INVALID


def test_ads_missing_marks_both_lost():
    r, dev, t = make_reader(0.0, 0.0)
    dev.fail = True
    r.begin()
    assert not r.sensor_ok_mask & (gr.OK_NH3 | gr.OK_H2S)
    out = r.read()
    assert out["flags"] & gr.FLAG_NH3_INVALID and out["flags"] & gr.FLAG_H2S_INVALID
