#!/usr/bin/env python3
"""
odor_system 적재 API 완료 기준 시험 (REQUEST_FOR_AI.md 6장).

- 표준 라이브러리만 사용. 모든 요청에 ?dry_run=1 을 붙이므로 서버 DB 에 저장되지 않는다.
- [기존] = 지금도 되어야 하는 것 (회귀 확인), [요청] = 이번 변경으로 되어야 하는 것.

    ODOR_INGEST_TOKEN=<토큰> python3 acceptance_test.py [--url http://221.159.102.58:8090]
                                                       [--weather-ids DX-01,FX-01,FX-02,FX-03,FX-04]
"""
import argparse
import json
import os
import sys
import urllib.error
import urllib.request

TS = "2026-12-02T09:00:{:02d}Z"   # dry_run 이라 저장되지 않지만, 실데이터와 겹치지 않는 시각으로


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--url", default="http://221.159.102.58:8090")
    ap.add_argument("--weather-ids", default="DX-01,FX-01,FX-02,FX-03,FX-04",
                    help="드론, FX-01, FX-02, FX-03, FX-04 순서의 weather 장비 ID")
    args = ap.parse_args()
    token = os.environ.get("ODOR_INGEST_TOKEN", "")
    if not token:
        sys.exit("ODOR_INGEST_TOKEN 환경변수에 장비 토큰을 넣어 주세요")
    endpoint = args.url.rstrip("/") + "/api/ingest?dry_run=1"
    wx_ids = [s.strip() for s in args.weather_ids.split(",")]
    if len(wx_ids) != 5:
        sys.exit("--weather-ids 는 5개 (드론, FX-01~04)")

    def post(records, tok=token):
        req = urllib.request.Request(
            endpoint, data=json.dumps({"records": records}).encode("utf-8"), method="POST",
            headers={"Content-Type": "application/json", "X-Device-Token": tok})
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return r.status, json.loads(r.read().decode("utf-8") or "{}")
        except urllib.error.HTTPError as e:
            try:
                return e.code, json.loads(e.read().decode("utf-8") or "{}")
            except ValueError:
                return e.code, {}

    n = iter(range(60))
    results = []

    def check(tag, name, records, expect_accepted, tok=token, expect_status=200):
        status, body = post(records, tok)
        if expect_status != 200:
            ok = status == expect_status
            detail = f"HTTP {status}"
        else:
            acc = body.get("accepted")
            ok = status == 200 and acc == expect_accepted and body.get("stored") is False
            rej = [r.get("error") for r in body.get("rejected", [])]
            detail = f"HTTP {status} accepted={acc} (기대 {expect_accepted})" + (f" rejected={rej}" if rej else "")
        results.append((tag, ok))
        print(f"{'PASS' if ok else 'FAIL'}  [{tag}] {name}: {detail}")

    def odor(sid, **kw):
        return {"kind": "odor", "sensor_id": sid, "ts": TS.format(next(n)), **kw}

    def weather(sid, **kw):
        return {"kind": "weather", "sensor_id": sid, "ts": TS.format(next(n)), **kw}

    print(f"대상: {endpoint}\n")

    # ---------------- [기존] 회귀
    check("기존", "odor DX-01 NH3/H2S + 위치", [odor("DX-01", nh3_ppb=830.0, h2s_ppb=21.0, so2_ppb=None,
                                                 lat=35.82, lon=127.14, alt_m=20.0)], 1)
    check("기존", "odor FX-01~04 NH3", [odor(f"FX-0{i}", nh3_ppb=1840.0) for i in range(1, 5)], 4)
    check("기존", "weather WX-01 온습도", [weather("WX-01", temp_c=22.5, humidity_pct=45.0, pressure_hpa=1008.0)], 1)
    check("기존", "battery DRN-01", [{"kind": "battery", "drone_id": "DRN-01", "ts": TS.format(next(n)),
                                      "voltage_v": 16.7}], 1)
    check("기존", "알 수 없는 kind 거절", [{"kind": "env", "sensor_id": "DX-01", "ts": TS.format(next(n)),
                                          "temp_c": 1}], 0)
    check("기존", "측정값 없는 odor 거절", [odor("DX-01", nh3_ppb=None, h2s_ppb=None)], 0)
    check("기존", "ts 없음 거절", [{"kind": "odor", "sensor_id": "DX-01", "nh3_ppb": 1.0}], 0)
    check("기존", "토큰 틀림 401", [odor("DX-01", nh3_ppb=1.0)], None, tok="wrong-token", expect_status=401)

    # ---------------- [요청] (A) weather 장비 등록
    names = ["드론", "FX-01", "FX-02", "FX-03", "FX-04"]
    for label, sid in zip(names, wx_ids):
        check("요청", f"(A) weather {sid} ({label}) 온습도", [weather(sid, temp_c=-3.25, humidity_pct=61.5)], 1)

    # ---------------- [요청] (B) odor 새 칸만 있어도 accepted
    for key, val in [("tvoc_ppb", 126), ("eco2_ppm", 501), ("voc_index", 112), ("nox_index", 1),
                     ("pm1_0_ugm3", 8), ("pm2_5_ugm3", 12), ("pm10_ugm3", 18)]:
        sid = "DX-01" if key in ("tvoc_ppb", "eco2_ppm") else "FX-01"
        check("요청", f"(B) odor {sid} {key} 단독", [odor(sid, nh3_ppb=None, h2s_ppb=None, **{key: val})], 1)

    # (B) 범위 밖 새 칸은 그 칸만 버리고 레코드는 받음 (NH3 가 살아 있으므로 accepted 1)
    check("요청", "(B) 범위 밖 voc_index=900 + NH3 -> 레코드는 accepted",
          [odor("FX-01", nh3_ppb=1840.0, voc_index=900)], 1)
    # (B) 범위 밖 새 칸만 있으면 측정값 없음 -> 거절
    check("요청", "(B) 범위 밖 voc_index=900 단독 -> 거절", [odor("FX-01", voc_index=900)], 0)

    # (B) 실제 관측소 레코드 전체
    check("요청", "(B) 관측소 전체 레코드 (NH3/H2S/VOC/NOx/PM + weather)",
          [odor("FX-01", nh3_ppb=1840, h2s_ppb=31, so2_ppb=None, voc_index=112, nox_index=1,
                pm1_0_ugm3=8, pm2_5_ugm3=12, pm10_ugm3=18, lat=35.8243, lon=127.1486),
           weather(wx_ids[1], temp_c=-3.25, humidity_pct=61.5, lat=35.8243, lon=127.1486)], 2)

    old = [ok for tag, ok in results if tag == "기존"]
    new = [ok for tag, ok in results if tag == "요청"]
    print(f"\n[기존] {sum(old)}/{len(old)} PASS   [요청] {sum(new)}/{len(new)} PASS")
    if not all(old):
        print("기존 동작이 깨졌습니다. 변경을 되돌리거나 고쳐 주세요.")
    sys.exit(0 if all(old) and all(new) else 1)


if __name__ == "__main__":
    main()
