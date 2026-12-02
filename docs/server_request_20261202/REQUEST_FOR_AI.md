# odor_system 서버 변경 요청: 온습도·VOC·미세먼지 수신 (드론 + 고정형 관측소)

> **AI 도구에 넣는 분께**: 이 파일 전체를 AI 코딩 도구(Claude Code, Cursor 등)에 그대로 넣고
> "이 요청서대로 odor_system 서버를 수정해 줘" 라고 하면 됩니다.
> 같은 폴더의 `acceptance_test.py` 가 완료 기준입니다. 수정 뒤 이 스크립트가 전부 PASS 면 끝입니다.

작성: 2026-12-02, 하드웨어 쪽 (이동형 드론 mob_01 / 고정형 관측소 fix_01~04 / LoRa 게이트웨이)
대상: `odor_system` 서버, 적재 API `POST http://221.159.102.58:8090/api/ingest`
(하드웨어 쪽 코드 주석상 위치: `odor_system/web/server.py` 의 `/api/ingest`, 장비 등록 `config.py`,
규격 `docs/HARDWARE_DATA_SPEC.md` 5-1-a. 실제 파일 이름이 다르면 같은 역할의 파일을 고치면 됩니다.)

---

## 0. AI 작업 지침 (요약)

1. 적재 API 의 **기존 동작은 하나도 바꾸지 않는다.** 기존 레코드(NH3/H2S/SO2, battery, weather WX-01)는 지금처럼 받아야 한다.
2. 새 칸은 모두 **선택(optional)** 이다. 없거나 `null` 이면 기존과 같게 처리한다.
3. 아래 1장의 "현재 동작"은 실제 서버에 `?dry_run=1` 로 보내 확인한 사실이다. 코드와 다르면 코드를 기준으로 하되 응답 형식은 유지한다.
4. 필요한 변경: (A) 장비 등록 추가, (B) `odor` 칸 7개 추가 + 검증 + DB 컬럼, (C) 대시보드 표시, (D) 시험 데이터 삭제.
5. 끝나면 `ODOR_INGEST_TOKEN=<토큰> python3 acceptance_test.py` 를 실행해 전부 PASS 인지 확인한다 (dry_run 만 쓰므로 DB 에 남지 않는다).

---

## 1. 현재 서버 동작 (2026-12-02, dry_run 으로 확인)

요청 형식:

```http
POST /api/ingest?dry_run=1
Content-Type: application/json
X-Device-Token: <장비 토큰>

{"records": [ {...}, {...} ]}
```

응답 형식 (유지할 것):

```json
{"received": 1, "accepted": 1, "duplicates": 0, "rejected": [{"index": 0, "error": "..."}], "mode": "live", "stored": false}
```

| 확인 항목 | 결과 |
|---|---|
| `kind` 허용값 | `odor`, `weather`, `battery`, `fire` (그 외: `kind 는 odor\|weather\|battery\|fire: 'env'`) |
| `odor` 측정값 칸 | `nh3_ppb`, `h2s_ppb`, `so2_ppb` 만. `tvoc_ppb`, `voc_index`, `pm2_5_ugm3` 등은 무시됨. 이것만 있으면 `측정값이 하나도 없다` |
| `odor` 등록 장비 | `DX-01`, `FX-01`, `FX-02`, `FX-03`, `FX-04` |
| `weather` 측정값 칸 | `temp_c`, `humidity_pct`, `pressure_hpa`, `wind_speed_ms`, `wind_dir_deg` |
| `weather` 등록 장비 | `WX-01` 만. `DX-01`, `FX-01~04`, `WX-02` 는 `등록되지 않은 장비: 'FX-01' (weather)` |
| `battery` | `drone_id: DRN-01`, `voltage_v`, `current_a`, `coulomb_ah`, `cell_temp_c` |
| 위치 | `lat`, `lon`, `alt_m` 를 odor/weather/battery 에 같이 보내면 받아짐 |
| `ts` 없음 | `ts 가 없다` |
| 토큰 틀림 | HTTP 401 |
| 중복 | (장비, ts) 같으면 `duplicates` 로 세고 건너뜀 |
| 범위 검사 | 없음 (`humidity_pct: 150` 도 accepted) |
| 숫자 아닌 값 | 측정값 없음으로 취급 |

---

## 2. 하드웨어가 실제로 내는 값

| 장비 | 서버 ID | 센서 | 값 |
|---|---|---|---|
| 드론 센서 묶음 mob_01 | `DX-01` | Gravity NH3·H2S | NH3, H2S (ppm → ppb 변환해 보냄) |
| | | **SGP30** | **TVOC (ppb), eCO2 (ppm)** |
| | | **BME688** | **온도, 습도, 기압** |
| 드론 기체 octo_01 | `DRN-01` | 비행 컨트롤러 | 배터리 전압, GPS |
| 고정형 관측소 fix_01~04 | `FX-01`~`FX-04` | ME3-NH3, 110-303 | NH3, H2S |
| | | **SGP41** | **VOC Index, NOx Index (1~500, 상대 지수. ppb 아님)** |
| | | **SHT31** | **온도, 습도** |
| | | **PMS7003** | **PM1.0, PM2.5, PM10 (µg/m³)** |

굵은 값이 지금 서버에 못 들어가는 값입니다. 관측소 값은 LoRa 로 게이트웨이까지 이미 오고 있고(게이트웨이 jsonl 에 원본 보관),
드론 값은 Wi-Fi 로 바로 보냅니다. 서버 칸만 생기면 하드웨어 쪽 변환 코드에 몇 줄 추가해 바로 보냅니다.

**주의: 드론 TVOC(ppb)와 관측소 VOC Index(1~500)는 단위가 다릅니다. 한 칸에 섞지 말고 별도 칸으로 받아 주세요.**

---

## 3. 변경 요청

### (A) 장비 등록: 같은 ID 를 `weather` 에도 등록

| 서버 ID | 추가할 kind | 이유 |
|---|---|---|
| `DX-01` | `weather` | 드론 BME688 온습도·기압 |
| `FX-01`, `FX-02`, `FX-03`, `FX-04` | `weather` | 관측소 SHT31 온습도 |

- 같은 장비가 odor 와 weather 를 같은 ID 로 보내는 방식입니다 (관측소 설치 좌표, 드론 위치를 공유).
- 별도 ID(예: `WX-02`, `WX-11`~`WX-14`)가 서버 구조상 더 낫다면 그렇게 해도 됩니다. 하드웨어 쪽 ID 는 설정값이라 바꾸기 쉽습니다. 정한 ID 를 알려만 주세요.
- 드론 탑재 온습도는 기체 발열·프롭워시 영향이 있으니 대시보드에서 `WX-01`(기상 관측) 과 구분해 표시해 주세요.

### (B) `odor` 레코드에 선택 칸 7개 추가

| 키 | 의미 | 단위 | 타입 | 유효 범위 (밖이면 그 칸만 null) | 보내는 장비 |
|---|---|---|---|---|---|
| `tvoc_ppb` | 총휘발성유기화합물 | ppb | number | 0 ~ 60000 | DX-01 (SGP30) |
| `eco2_ppm` | 등가 CO2 (TVOC 추정값, 실제 CO2 아님) | ppm | number | 400 ~ 60000 | DX-01 (SGP30) |
| `voc_index` | VOC 지수 | 1~500 | number | 1 ~ 500 | FX-0N (SGP41) |
| `nox_index` | NOx 지수 | 1~500 | number | 1 ~ 500 | FX-0N (SGP41) |
| `pm1_0_ugm3` | PM1.0 | µg/m³ | number | 0 ~ 1000 | FX-0N (PMS7003) |
| `pm2_5_ugm3` | PM2.5 | µg/m³ | number | 0 ~ 1000 | FX-0N (PMS7003) |
| `pm10_ugm3` | PM10 | µg/m³ | number | 0 ~ 1000 | FX-0N (PMS7003) |

규칙:

- **"측정값이 하나도 없다" 판정에 새 칸도 포함**합니다. 예: NH3/H2S 가 null 이고 `voc_index` 만 있어도 accepted.
- 범위 밖 값은 레코드를 거절하지 말고 그 칸만 `null` 로 저장합니다 (다른 값은 살림).
- 키 이름은 하드웨어 규격(`DATA_SPEC.md` v0.2, `LORA_PACKET.md`)과 같게 맞춘 것입니다. 바꾸지 말아 주세요.

### (C) 대시보드

- 장비 상세/그래프에 새 항목 표시: 드론 `TVOC`, `eCO2`, 관측소 `VOC Index`, `NOx Index`, `PM1.0/2.5/10`, 온습도(weather).
- VOC Index 는 "지수(1~500, 100 = 평소)" 로 표기해 ppb 와 혼동이 없게.

### (D) 시험용 가짜 데이터 삭제 (live 로 저장된 것)

| ts 범위 (UTC) | 장비 | 건수 |
|---|---|---|
| 2026-11-26T07:14:16Z ~ 07:14:25Z | odor DX-01 10, battery DRN-01 10 | 20 |
| 2026-12-02T04:06:21Z ~ 04:06:50Z | odor DX-01 30, battery DRN-01 30 | 60 |

다른 데이터를 지우지 않도록 **장비 ID + ts 범위 두 조건을 모두** 걸어 주세요. 지우기 전 건수가 위 표와 같은지 먼저 확인 부탁드립니다.

### (E) 대시보드 조회 계정

하드웨어 쪽에서 적재 결과를 확인할 수 있게 조회 계정(Basic 인증 realm `odor-monitor`)을 부탁드립니다.

---

## 4. 참고 구현 (서버 코드 구조를 몰라 쓴 예시. 기존 코드 방식에 맞춰 옮기면 됩니다)

### 4-1. 칸 정의와 검증

```python
# 기존 odor 칸에 이어 붙인다. (key, 최소, 최대). None 이면 범위 검사 안 함
ODOR_FIELDS = {
    "nh3_ppb": None, "h2s_ppb": None, "so2_ppb": None,          # 기존
    "tvoc_ppb": (0, 60000), "eco2_ppm": (400, 60000),           # 드론 SGP30
    "voc_index": (1, 500), "nox_index": (1, 500),               # 관측소 SGP41
    "pm1_0_ugm3": (0, 1000), "pm2_5_ugm3": (0, 1000), "pm10_ugm3": (0, 1000),  # 관측소 PMS7003
}

def clean_measurements(rec: dict, fields: dict) -> dict:
    """숫자만 남기고, 범위 밖은 그 칸만 None. bool 은 숫자로 보지 않는다"""
    out = {}
    for key, rng in fields.items():
        v = rec.get(key)
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            out[key] = None
            continue
        v = float(v)
        if rng is not None and not (rng[0] <= v <= rng[1]):
            v = None
        out[key] = v
    return out

# 기존 "측정값이 하나도 없다" 검사 자리:
vals = clean_measurements(rec, ODOR_FIELDS)
if all(v is None for v in vals.values()):
    reject(index, "측정값이 하나도 없다")
```

### 4-2. 장비 등록 (config.py 형태 예시)

```python
# kind 별 등록 장비. 같은 ID 를 여러 kind 에 둔다
DEVICES = {
    "odor":    {"DX-01", "FX-01", "FX-02", "FX-03", "FX-04"},
    "weather": {"WX-01", "DX-01", "FX-01", "FX-02", "FX-03", "FX-04"},   # 추가: DX-01, FX-01~04
    "battery": {"DRN-01"},
    "fire":    set(),   # 지금 등록 없음 (그대로)
}
```

### 4-3. DB 컬럼 (SQLite/PostgreSQL 예시. 테이블 이름은 실제 것으로)

```sql
ALTER TABLE odor ADD COLUMN tvoc_ppb   REAL;
ALTER TABLE odor ADD COLUMN eco2_ppm   REAL;
ALTER TABLE odor ADD COLUMN voc_index  REAL;
ALTER TABLE odor ADD COLUMN nox_index  REAL;
ALTER TABLE odor ADD COLUMN pm1_0_ugm3 REAL;
ALTER TABLE odor ADD COLUMN pm2_5_ugm3 REAL;
ALTER TABLE odor ADD COLUMN pm10_ugm3  REAL;
```

### 4-4. (D) 삭제 예시 (먼저 SELECT COUNT 로 건수 확인)

```sql
-- 기대: 10, 10, 30, 30
SELECT COUNT(*) FROM odor    WHERE sensor_id='DX-01' AND ts BETWEEN '2026-11-26T07:14:16Z' AND '2026-11-26T07:14:25.999Z';
SELECT COUNT(*) FROM battery WHERE drone_id ='DRN-01' AND ts BETWEEN '2026-11-26T07:14:16Z' AND '2026-11-26T07:14:25.999Z';
SELECT COUNT(*) FROM odor    WHERE sensor_id='DX-01' AND ts BETWEEN '2026-12-02T04:06:21Z' AND '2026-12-02T04:06:50.999Z';
SELECT COUNT(*) FROM battery WHERE drone_id ='DRN-01' AND ts BETWEEN '2026-12-02T04:06:21Z' AND '2026-12-02T04:06:50.999Z';
-- 건수가 맞으면 같은 조건으로 DELETE
```

---

## 5. 하드웨어가 보낼 레코드 예시 (변경 후)

드론 (1초마다):

```json
{"records": [
  {"kind": "odor", "sensor_id": "DX-01", "ts": "2026-12-02T04:37:33.600Z",
   "nh3_ppb": null, "h2s_ppb": null, "so2_ppb": null, "tvoc_ppb": 126, "eco2_ppm": 501,
   "lat": 35.82427, "lon": 127.14832, "alt_m": 20.0},
  {"kind": "weather", "sensor_id": "DX-01", "ts": "2026-12-02T04:37:33.600Z",
   "temp_c": 27.86, "humidity_pct": 21.8, "pressure_hpa": 1017.35,
   "lat": 35.82427, "lon": 127.14832, "alt_m": 20.0},
  {"kind": "battery", "drone_id": "DRN-01", "ts": "2026-12-02T04:37:33.600Z", "voltage_v": 16.7,
   "lat": 35.82427, "lon": 127.14832, "alt_m": 20.0}
]}
```

고정형 관측소 (게이트웨이가 LoRa 수신 후, 수 분 평균마다):

```json
{"records": [
  {"kind": "odor", "sensor_id": "FX-01", "ts": "2026-12-02T05:12:00Z",
   "nh3_ppb": 1840, "h2s_ppb": 31, "so2_ppb": null,
   "voc_index": 112, "nox_index": 1, "pm1_0_ugm3": 8, "pm2_5_ugm3": 12, "pm10_ugm3": 18,
   "lat": 35.8243, "lon": 127.1486},
  {"kind": "weather", "sensor_id": "FX-01", "ts": "2026-12-02T05:12:00Z",
   "temp_c": -3.25, "humidity_pct": 61.5, "lat": 35.8243, "lon": 127.1486}
]}
```

---

## 6. 완료 기준

같은 폴더의 `acceptance_test.py` (표준 라이브러리만, `dry_run=1` 만 사용해 DB 에 남지 않음):

```bash
ODOR_INGEST_TOKEN=<장비 토큰> python3 acceptance_test.py            # 기본 주소 http://221.159.102.58:8090
ODOR_INGEST_TOKEN=<장비 토큰> python3 acceptance_test.py --url http://localhost:8090   # 개발 서버
```

- `[기존]` 항목은 지금도 PASS 여야 하고 변경 뒤에도 PASS 여야 합니다 (회귀 확인).
- `[요청]` 항목은 지금은 FAIL, 변경 뒤 PASS 가 목표입니다.
- 별도 ID 를 쓰기로 했다면 `--weather-ids WX-02,WX-11,WX-12,WX-13,WX-14` 처럼 넘기면 됩니다 (순서: 드론, FX-01~04).

변경이 끝나면 정한 장비 ID 와 반영 시각만 알려 주세요. 하드웨어 쪽 게이트웨이·드론 송신을 켜겠습니다.
