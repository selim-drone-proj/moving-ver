"""ROS 없이 도는 계산 시험"""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from odor_sim import fc_params, plume, survey  # noqa: E402
from odor_sim.geo import LocalFrame, downwind_axes, rotate_to_enu  # noqa: E402
from odor_sim.odor_map import OdorMap  # noqa: E402


def test_geo_round_trip_and_scale():
    f = LocalFrame(35.8242, 127.148)
    e, n = f.to_enu(*f.to_lla(120.0, -80.0))
    assert (e, n) == pytest.approx((120.0, -80.0), abs=1e-6)
    assert f.to_enu(35.8242 + 1 / 3600, 127.148)[1] == pytest.approx(30.82, abs=0.02)   # 위도 1초 (북위 36도 부근)


@pytest.mark.parametrize("wind_from, expected", [(270, (1, 0)), (0, (0, -1)), (90, (-1, 0)), (180, (0, 1))])
def test_wind_blows_away_from_its_name(wind_from, expected):
    assert downwind_axes(wind_from)[0] == pytest.approx(expected, abs=1e-9)      # 서풍(270)은 동쪽으로 분다


def test_plume_shape():
    p = plume.Plume(wind_from_deg=270.0)
    c = p.nh3_ppm(80, 0, 15)
    assert c > 0
    assert p.nh3_ppm(-10, 0, 15) == 0.0                                   # 풍상 쪽은 0
    assert p.nh3_ppm(80, 20, 15) == pytest.approx(p.nh3_ppm(80, -20, 15))  # 좌우 대칭
    assert p.nh3_ppm(80, 20, 15) < c
    assert plume.Plume(nh3_gps=26.0).nh3_ppm(80, 0, 15) == pytest.approx(2 * c)


def test_plume_conserves_mass():
    """풍하 어느 단면에서든 (농도 x 풍속) 을 더하면 발생량과 같아야 한다"""
    p = plume.Plume(nh3_gps=13.0, wind_mps=3.0)
    for x in (40.0, 120.0):
        s = sum(p.nh3_ppm(x, y, z + 0.5) for y in range(-150, 151) for z in range(0, 150))
        gps = s * plume.M_NH3 / plume.MOLAR_L / 1000.0 * 3.0
        assert gps == pytest.approx(13.0, rel=0.02)


def test_sensor_lag_reaches_90_percent_at_t90():
    lag = plume.SensorLag(t90_s=150.0)
    lag.update(0.0, 1.0)
    for _ in range(150):
        y = lag.update(10.0, 1.0)
    assert y == pytest.approx(9.0, abs=0.01)
    assert plume.SensorLag(0.0, 1.0).update(3.4, 1.0) == 3.0


@pytest.mark.parametrize("wind", [0.0, 270.0, 35.0])
def test_lawnmower_covers_area(wind):
    src = (-50.0, 60.0)
    pts = survey.lawnmower(src, wind, 20.0, 120.0, 45.0, 20.0)
    assert len(pts) == 14
    corners = [rotate_to_enu(src, wind, a, c) for a in (20.0, 140.0) for c in (-45.0, 45.0)]
    assert all(min(math.dist(p, c) for p in pts) < 1e-6 for c in corners)
    legs = [math.dist(a, b) for a, b in zip(pts, pts[1:])]
    assert legs[::2] == pytest.approx([90.0] * 7) and legs[1::2] == pytest.approx([20.0] * 6)
    assert math.dist(pts[0], (0, 0)) == pytest.approx(min(math.dist(c, (0, 0)) for c in corners))


def test_odor_map_finds_peak_and_skips_far_cells():
    m = OdorMap(5.0, 15.0)
    assert m.peak() is None
    for e in range(0, 101, 5):
        for n in (0, 20, 40):
            m.add(e, n, math.exp(-((e - 60) ** 2 + (n - 20) ** 2) / 400))
    m.add(float("nan"), 0, 1)
    e, n, _ = m.peak()
    assert math.dist((e, n), (60, 20)) < 6
    cells, v = m.grid()
    assert len(cells) == len(v) and cells[:, 0].max() <= 115


def test_fc_params_formats_and_filter():
    mp = "#NOTE: 2026\nRTL_ALT,2000\nWPNAV_SPEED,500\nATC_RAT_RLL_P,0.21\nCOMPASS_OFS_X,12\nSERIAL2_BAUD,921\n"
    p = fc_params.parse(mp)
    assert p["ATC_RAT_RLL_P"] == 0.21 and len(p) == 5
    assert fc_params.for_sim(p) == {"RTL_ALT": 2000.0, "WPNAV_SPEED": 500.0}
    assert fc_params.parse("RTL_ALT_M        20.0\n1 1 WP_SPD 5 9\n") == {"RTL_ALT_M": 20.0, "WP_SPD": 5.0}
    assert fc_params.parse(fc_params.dump(p)) == p
    with pytest.raises(ValueError, match="1 번째 줄"):
        fc_params.parse("<html>")
