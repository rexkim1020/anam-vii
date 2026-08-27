# ============================================================================
# wt901.py  —  WT901 9축 IMU 파서 + 자이로 적분 기울기(tilt) 추정
# ----------------------------------------------------------------------------
# WitMotion 프로토콜: 11바이트 프레임
#   [0]=0x55  [1]=타입  [2..9]=데이터(int16 x4, little-endian)  [10]=체크섬
#   체크섬 = (프레임[0..9] 합) & 0xFF
#
#   타입 0x51 가속도 : ax, ay, az, temp     (ax = raw/32768*16 [g])
#   타입 0x52 각속도 : wx, wy, wz, (volt)    (wx = raw/32768*2000 [deg/s])
#   타입 0x53 각도   : roll, pitch, yaw, ver (raw/32768*180 [deg])
#   타입 0x54 지자기 : hx, hy, hz, temp      (raw 그대로)
#
# ★ 예전 파서와 달리 체크섬을 검증한다. 깨진 프레임이 가짜 -1g를 만들어
#   오점화를 유발하는 것을 막기 위함.
# ============================================================================
import struct
import math
import time
from machine import UART, Pin
import config


class WT901:
    def __init__(self, baud=None):
        self._baud = baud if baud is not None else config.BAUD_IMU
        self.uart = UART(config.UART_IMU_ID, baudrate=self._baud,
                         tx=Pin(config.PIN_IMU_TX), rx=Pin(config.PIN_IMU_RX))
        self._buf = bytearray()

        # 최신 센서값 (Core0가 갱신, Core1이 읽음 → main에서 락으로 스냅샷)
        self.accel = [0.0, 0.0, 0.0]   # g
        self.gyro  = [0.0, 0.0, 0.0]   # deg/s
        self.angle = [0.0, 0.0, 0.0]   # deg  (WT901 융합각: roll/pitch/yaw)
        self.mag   = [0, 0, 0]         # raw
        self.temp  = 0.0

        # --- 자이로 적분 tilt 상태 ---
        self._axial = config.IMU_AXIAL_AXIS
        _lat = [i for i in range(3) if i != self._axial]
        self._lat0, self._lat1 = _lat[0], _lat[1]
        self._tx = 0.0          # 측면축0 누적각
        self._ty = 0.0          # 측면축1 누적각
        self.tilt = 0.0         # 수직 대비 기울기 [deg]
        self._tilt_last = None
        self._tilt_reset_pending = False

    # ------------------------------------------------------------------
    def update(self):
        """UART 버퍼를 읽어 프레임 단위로 파싱. 갱신되면 True.
        ※ MicroPython bytearray는 del(삭제)을 지원하지 않으므로
          인덱스(i)로 훑고, 마지막에 슬라이스 재할당으로 소비한다.
          struct.unpack_from 으로 프레임별 슬라이스 할당도 피한다."""
        n = self.uart.any()
        if n:
            data = self.uart.read(n)
            if data:
                self._buf += data
        buf = self._buf
        ln = len(buf)
        i = 0
        updated = False
        while ln - i >= 11:
            if buf[i] != 0x55:
                i += 1                     # 헤더 아님 → 1바이트 전진(재동기)
                continue
            cs = 0
            for k in range(i, i + 10):
                cs += buf[k]
            if (cs & 0xFF) != buf[i + 10]:
                i += 1                     # 체크섬 불일치 → 재동기
                continue
            self._decode(buf, i)
            i += 11
            updated = True
        # 처리한 만큼 소비 (del 대신 슬라이스 재할당)
        if i > 0:
            self._buf = buf[i:]
        # 폭주 방지
        if len(self._buf) > 256:
            self._buf = self._buf[-64:]
        return updated

    def _decode(self, buf, i):
        t = buf[i + 1]
        if t == 0x51:
            ax, ay, az, tp = struct.unpack_from('<hhhh', buf, i + 2)
            self.accel[0] = ax / 32768.0 * 16.0
            self.accel[1] = ay / 32768.0 * 16.0
            self.accel[2] = az / 32768.0 * 16.0
            self.temp = tp / 100.0
        elif t == 0x52:
            wx, wy, wz, _v = struct.unpack_from('<hhhh', buf, i + 2)
            self.gyro[0] = wx / 32768.0 * 2000.0
            self.gyro[1] = wy / 32768.0 * 2000.0
            self.gyro[2] = wz / 32768.0 * 2000.0
            self._integrate_tilt()         # 자이로 프레임마다 tilt 적분
        elif t == 0x53:
            r, p, y, _ver = struct.unpack_from('<hhhh', buf, i + 2)
            self.angle[0] = r / 32768.0 * 180.0
            self.angle[1] = p / 32768.0 * 180.0
            self.angle[2] = y / 32768.0 * 180.0
        elif t == 0x54:
            hx, hy, hz, _t = struct.unpack_from('<hhhh', buf, i + 2)
            self.mag[0] = hx
            self.mag[1] = hy
            self.mag[2] = hz

    # ------------------------------------------------------------------
    # 기울기: 발사 순간 수직=0으로 리셋하고, 로켓 장축에 수직인 두 자이로
    #        축을 적분해 누적. 가속도 기반과 달리 추력/자유낙하에 안 흔들린다.
    # ------------------------------------------------------------------
    def _integrate_tilt(self):
        now = time.ticks_ms()
        if self._tilt_reset_pending:
            self._tx = 0.0
            self._ty = 0.0
            self.tilt = 0.0
            self._tilt_last = now
            self._tilt_reset_pending = False
            return
        if self._tilt_last is None:
            self._tilt_last = now
            return
        dt = time.ticks_diff(now, self._tilt_last) / 1000.0
        self._tilt_last = now
        if dt <= 0.0 or dt > 0.5:           # 비정상 dt 방어
            return
        self._tx += self.gyro[self._lat0] * dt
        self._ty += self.gyro[self._lat1] * dt
        self.tilt = math.sqrt(self._tx * self._tx + self._ty * self._ty)

    def reset_tilt(self):
        """발사 인식 시 호출. 다음 자이로 프레임에서 0으로 리셋된다(레이스 회피)."""
        self._tilt_reset_pending = True

    # ------------------------------------------------------------------
    def axial_accel(self):
        """로켓 장축 방향 가속도 [g]. burnout 판정용."""
        return self.accel[self._axial]

    def health_check(self, timeout_ms=1500):
        """timeout 안에 체크섬 통과 프레임을 하나라도 받으면 True."""
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < timeout_ms:
            if self.update():
                return True
            time.sleep_ms(5)
        return False

    def set_baud(self, baud):
        """자동 보드레이트 탐색용. UART 재초기화."""
        self._baud = baud
        self.uart.init(baudrate=baud, tx=Pin(config.PIN_IMU_TX),
                       rx=Pin(config.PIN_IMU_RX))
        self._buf = bytearray()
