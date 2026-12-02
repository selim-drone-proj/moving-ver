"""
ads1115.py - TI ADS1115 16비트 ADC (I2C, 기본 주소 0x48. ADDR 핀 GND)

고정형 관측소와 같은 증폭 보드(OPA2333 TIA + 2.5 V 기준)를 읽는다.
기준 전압이 A3 에 들어오므로 A0-A3 (NH3), A1-A3 (H2S) 를 차동으로 읽는다 (firmware/fix_station 과 같음).

레지스터
  0x00 변환 결과 (부호 있는 16비트, 빅엔디언)
  0x01 설정. 한 번 변환(single-shot): OS=1 | MUX | PGA | MODE=1 | DR | 비교기 끔(0b11)
변환 시간은 128 SPS 에서 약 8 ms. OS 비트가 다시 1 이 되면 끝난 것.
"""
from __future__ import annotations

import time

from .i2c_bus import I2CBus

REG_CONV = 0x00
REG_CONFIG = 0x01

MUX = {"0-1": 0b000, "0-3": 0b001, "1-3": 0b010, "2-3": 0b011,
       "0": 0b100, "1": 0b101, "2": 0b110, "3": 0b111}
# PGA 코드 -> 풀스케일 V. 증폭 보드 출력은 Vref 기준 ±1 V 안쪽이라 ±2.048 V (펌웨어 GAIN_TWO 와 같음)
PGA = {6.144: 0b000, 4.096: 0b001, 2.048: 0b010, 1.024: 0b011, 0.512: 0b100, 0.256: 0b101}
DR_128 = 0b100


class AdsError(IOError):
    """변환이 끝나지 않음 등"""


def config_word(mux: str, fsr: float = 2.048) -> int:
    return (1 << 15) | (MUX[mux] << 12) | (PGA[fsr] << 9) | (1 << 8) | (DR_128 << 5) | 0b11


class ADS1115:
    def __init__(self, bus: I2CBus, addr: int = 0x48, fsr: float = 2.048, sleep=time.sleep):
        if fsr not in PGA:
            raise ValueError(f"fsr 는 {sorted(PGA)} 중 하나: {fsr}")
        self.bus = bus
        self.addr = addr
        self.fsr = fsr
        self.sleep = sleep

    def begin(self) -> str:
        """설정 레지스터를 읽어 응답하는지 본다. 실패하면 OSError"""
        cfg = self.bus.write_read(self.addr, bytes([REG_CONFIG]), 2)
        if len(cfg) != 2:
            raise AdsError(f"ADS1115 0x{self.addr:02x} 설정 레지스터 응답 길이 {len(cfg)}")
        return f"ADS1115 0x{self.addr:02x}"

    def read_uv(self, mux: str) -> float:
        """한 번 변환해 µV 로. mux 는 '0-3', '1-3' 등"""
        w = config_word(mux, self.fsr)
        self.bus.write(self.addr, bytes([REG_CONFIG, w >> 8, w & 0xFF]))
        for _ in range(10):
            self.sleep(0.009)
            cfg = self.bus.write_read(self.addr, bytes([REG_CONFIG]), 2)
            if cfg[0] & 0x80:                       # OS=1: 변환 끝
                break
        else:
            raise AdsError(f"ADS1115 0x{self.addr:02x} 변환이 끝나지 않음 ({mux})")
        raw = self.bus.write_read(self.addr, bytes([REG_CONV]), 2)
        code = int.from_bytes(raw, "big", signed=True)
        return code * self.fsr / 32768.0 * 1e6
