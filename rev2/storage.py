# ============================================================================
# storage.py  —  SD 로깅 + 브라운아웃 복구 저장(핑퐁)
# ----------------------------------------------------------------------------
# SD는 비행 필수부품이 아니다(없어도 비행 로직은 돈다). 그래서 실패해도
# 예외를 삼키고 self.ok=False로만 표시한다.
#
# 브라운아웃 복구 저장 원칙:
#  - 슬롯 2개(A/B)를 번갈아 기록(핑퐁). 쓰다가 전원이 꺼져 한쪽이 깨져도
#    다른 쪽에 직전 정상값이 남는다.
#  - 각 레코드에 시퀀스번호 + 체크섬. 부팅 시 두 슬롯 중 '체크섬 통과 &
#    시퀀스 최대'를 채택.
#  - 파일은 부팅 때 고정크기로 미리 만들고 "r+b"로 열어 seek(0) 후 제자리
#    덮어쓰기 → FAT/디렉토리 메타데이터를 안 건드려 손상 위험을 줄인다.
# ============================================================================
import os
import struct
import time
from machine import SPI, Pin
import sdcard
import config


# seq(I) mode(b) elapsed_ms(I) ignited(B) ignite_elapsed_ms(I)
# para(B) cansat(B) tilt_abort(B) altitude(f) sea_level_hpa(f)
_REC_FMT = '<IbIBIBBBff'
_REC_SIZE = struct.calcsize(_REC_FMT)     # 25
_SLOT_SIZE = _REC_SIZE + 1                 # +crc = 26


def _crc8(b):
    return sum(b) & 0xFF


class Storage:
    def __init__(self):
        self.ok = False
        self._log = None
        self._log_path = None
        self._seq = 0
        self._slotA = None
        self._slotB = None
        # 전원 인가 직후 카드/+5V 부스트가 안정될 시간을 충분히 준다(핵심).
        time.sleep_ms(600)
        # 카드 준비 지연으로 초기 마운트가 자주 실패 → 백오프(점점 길게) 재시도.
        for attempt in range(12):
            try:
                spi = SPI(config.SPI_SD_ID,
                          baudrate=1_000_000,
                          sck=Pin(config.PIN_SD_SCK),
                          mosi=Pin(config.PIN_SD_MOSI),
                          miso=Pin(config.PIN_SD_MISO))
                cs = Pin(config.PIN_SD_CS, Pin.OUT)
                sd = sdcard.SDCard(spi, cs)          # 표준 드라이버(초기화 포함)
                try:
                    os.umount(config.SD_MOUNT)       # 이전 마운트 잔재 정리
                except Exception:
                    pass
                os.mount(sd, config.SD_MOUNT)
                self.ok = True
                self._slotA = self._open_slot(config.PERSIST_SLOT_A)
                self._slotB = self._open_slot(config.PERSIST_SLOT_B)
                print("[SD] mount 성공 (시도 %d)" % (attempt + 1))
                break
            except Exception as e:
                print("[SD] mount 실패 (시도 %d): %s" % (attempt + 1, e))
                time.sleep_ms(150 + attempt * 100)   # 150,250,...1250ms 백오프
        else:
            self.ok = False
            print("[SD] 12회 실패 → SD 없이 진행")

    # ---------------- 로깅 ----------------
    def open_log(self, path=None, header=None):
        if not self.ok:
            return
        self._log_path = path or (config.SD_MOUNT + "/flight.csv")
        try:
            self._log = open(self._log_path, "a")
            if header:
                self._log.write(header + "\n")
                self._log.flush()
            print("[SD] 로그 시작:", self._log_path)
        except Exception as e:
            print("[SD] 로그 열기 실패:", e)
            self._log = None

    def reopen_log(self):
        """닫았다 다시 열어 디스크에 확실히 커밋(전원 급차단에도 로그 보존)."""
        if self._log is None:
            return
        try:
            self._log.flush()
            self._log.close()
            self._log = open(self._log_path, "a")
        except Exception:
            self._log = None

    def log(self, line):
        if self._log is None:
            return
        try:
            self._log.write(line)
            self._log.write("\n")
        except Exception:
            pass

    def flush_log(self):
        if self._log is not None:
            try:
                self._log.flush()
            except Exception:
                pass

    def close_log(self):
        if self._log is not None:
            try:
                self._log.flush()
                self._log.close()
            except Exception:
                pass
            self._log = None

    # ---------------- 브라운아웃 복구 저장 ----------------
    def _open_slot(self, path):
        try:
            try:
                f = open(path, "r+b")           # 이미 있으면 그대로
            except OSError:
                f = open(path, "wb")            # 없으면 고정크기로 생성
                f.write(b'\x00' * _SLOT_SIZE)
                f.flush()
                f.close()
                f = open(path, "r+b")
            return f
        except Exception as e:
            print("[SD] 슬롯 열기 실패:", path, e)
            return None

    def save_state(self, mode, elapsed_ms, ignited, ignite_elapsed_ms,
                   para, cansat, tilt_abort, altitude, sea_level_hpa):
        """비행 상태를 핑퐁 슬롯에 저장. 실패해도 조용히 넘어간다."""
        if not self.ok:
            return
        self._seq += 1
        f = self._slotA if (self._seq & 1) else self._slotB
        if f is None:
            return
        try:
            body = struct.pack(_REC_FMT, self._seq, mode, elapsed_ms,
                               1 if ignited else 0, ignite_elapsed_ms,
                               1 if para else 0, 1 if cansat else 0,
                               1 if tilt_abort else 0, altitude, sea_level_hpa)
            f.seek(0)
            f.write(body)
            f.write(bytes([_crc8(body)]))
            f.flush()
        except Exception:
            pass

    def clear_state(self):
        """저장된 비행상태를 무효화(발사대 새 시작용)."""
        for f in (self._slotA, self._slotB):
            try:
                if f is not None:
                    f.seek(0)
                    f.write(b'\x00' * _SLOT_SIZE)
                    f.flush()
            except Exception:
                pass
        self._seq = 0

    def load_state(self):
        """두 슬롯 중 체크섬 통과 & 시퀀스 최대인 레코드를 dict로 반환. 없으면 None."""
        best = None
        for path in (config.PERSIST_SLOT_A, config.PERSIST_SLOT_B):
            rec = self._read_slot(path)
            if rec is None:
                continue
            if best is None or rec['seq'] > best['seq']:
                best = rec
        if best is not None:
            self._seq = best['seq']            # 이어서 증가하도록
        return best

    def _read_slot(self, path):
        try:
            with open(path, "rb") as f:
                raw = f.read(_SLOT_SIZE)
        except Exception:
            return None
        if raw is None or len(raw) < _SLOT_SIZE:
            return None
        body, crc = raw[:_REC_SIZE], raw[_REC_SIZE]
        if _crc8(body) != crc:
            return None
        (seq, mode, elapsed_ms, ignited, ignite_elapsed_ms,
         para, cansat, tilt_abort, altitude, slp) = struct.unpack(_REC_FMT, body)
        if seq == 0:                           # 초기 빈 슬롯
            return None
        return {
            'seq': seq, 'mode': mode, 'elapsed_ms': elapsed_ms,
            'ignited': bool(ignited), 'ignite_elapsed_ms': ignite_elapsed_ms,
            'para': bool(para), 'cansat': bool(cansat),
            'tilt_abort': bool(tilt_abort), 'altitude': altitude,
            'sea_level_hpa': slp,
        }
