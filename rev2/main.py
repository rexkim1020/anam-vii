# ============================================================================
# main.py  —  2단부 에비오닉스 메인 (단일코어 슈퍼루프)
# ----------------------------------------------------------------------------
#  RP2040 MicroPython의 _thread(듀얼코어)는 두 코어 동시 할당/GC 시 행이 걸리는
#  불안정 사례가 있어, 결정 로직을 메인 루프에서 직접 돌리는 단일코어로 구성한다.
#  루프 한 바퀴를 try/except로 감싸 어떤 오류도 전체를 멈추지 못하게 한다.
#
#  안전 핵심(= hal.py에 캡슐화):
#    · 점화 GP27 액티브 로우 → boot.py에서 이미 HIGH(OFF)로 확정
#    · 서보 반전 PWM → hal.Servo 가 처리
# ============================================================================
import time
import gc

import config
from hal import Servo, Igniter, Buzzer, Umbilical
from wt901 import WT901
# E32/지상국 텔레메트리 제거됨 (mod2) — 센서+상태머신+서보사출+SD로깅+부저만

# SD/기압계는 비행 필수부품이 아니므로, 라이브러리가 없어도 비행은 진행되게 함
try:
    from storage import Storage
except Exception as _e:
    print("[SD] storage/sdcard 임포트 실패:", _e)

    class Storage:      # 스텁: SD 없이도 동작
        def __init__(self):
            self.ok = False
        def load_state(self):
            return None
        def open_log(self, *a, **k):
            pass
        def log(self, *a, **k):
            pass
        def flush_log(self):
            pass
        def close_log(self):
            pass
        def save_state(self, *a, **k):
            pass

try:
    from bmp581 import BMP581
except Exception:
    BMP581 = None


# ============================================================================
# 비행 결정 로직 (메인 루프에서 매 바퀴 step() 호출)
# ============================================================================
class FlightController:
    def __init__(self, imu, servo_para, servo_can1, servo_can2,
                 igniter, umb_safety, umb_launch, recovery=None):
        self.imu = imu
        self.s_para = servo_para
        self.s_can1 = servo_can1
        self.s_can2 = servo_can2
        self.ign = igniter
        self.umb_safety = umb_safety
        self.umb_launch = umb_launch

        # 공개 상태 (메인 루프가 로깅/텔레메트리/저장에 직접 읽음)
        self.mode = config.MODE_0
        self.launch_t0 = 0
        self.ignite_t0 = 0
        self.ignited = False
        self.para = False
        self.para_by_tilt = False
        self.para_time = 0
        self.cansat = False

        # 내부 타이머
        self._both_disc_since = None
        self._bo_since = None
        self._burnout = False
        self._burnout_time = 0
        self._tilt_since = None
        self._ignite_off_at = None

        if recovery is not None:
            self._apply_recovery(recovery)

    # ------------------------------------------------------------------
    def _apply_recovery(self, r):
        now = time.ticks_ms()
        self.mode = r['mode']
        self.launch_t0 = time.ticks_add(now, -r['elapsed_ms'])
        self.ignited = r['ignited']
        if r['ignited']:
            self.ignite_t0 = time.ticks_add(now, -r['ignite_elapsed_ms'])
        self.para = r['para']
        self.para_by_tilt = r['tilt_abort']
        self.cansat = r['cansat']
        if self.para:
            self.para_time = now
        print("[복구] mode=%d 재진입 (launch+%.1fs)" %
              (self.mode, r['elapsed_ms'] / 1000.0))

    # ------------------------------------------------------------------
    def _burnout_check(self, axial_acc, now):
        if axial_acc <= config.BURNOUT_ACCEL_G:
            if self._bo_since is None:
                self._bo_since = now
            elif time.ticks_diff(now, self._bo_since) >= config.BURNOUT_HOLD_MS:
                return True
        else:
            self._bo_since = None
        return False

    def _tilt_over(self, tilt, now):
        if time.ticks_diff(now, self.launch_t0) < config.TILT_ARM_AFTER_LAUNCH_MS:
            self._tilt_since = None
            return False
        if tilt > config.IGNITE_TILT_ABORT_DEG:
            if self._tilt_since is None:
                self._tilt_since = now
            elif time.ticks_diff(now, self._tilt_since) >= config.TILT_ABORT_HOLD_MS:
                return True
        else:
            self._tilt_since = None
        return False

    def _deploy_para(self, now, by_tilt):
        self.s_para.release()
        self.para = True
        self.para_by_tilt = by_tilt
        self.para_time = now
        print("[사출] 2단부 낙하산 (SERVO1)%s" % (" - tilt어보트" if by_tilt else ""))

    def _deploy_cansat(self):
        # 두 서보 동시 돌입 방지 (5V 처짐 완화) — 사출 순간의 짧은 블로킹은 허용
        self.s_can1.release()
        time.sleep_ms(250)
        self.s_can2.release()
        self.cansat = True
        print("[사출] 캔위성 (SERVO2/3)")

    # ------------------------------------------------------------------
    def step(self, now, altitude, baro_ok):
        # 점화펄스 3초 종료 (모드 무관)
        if self._ignite_off_at is not None and \
                time.ticks_diff(now, self._ignite_off_at) >= 0:
            self.ign.off()
            self._ignite_off_at = None
            print("[점화] 펄스 종료, 릴레이 OFF")

        # 센서값 직접 읽기 (단일코어라 락 불필요)
        axial = self.imu.axial_accel()
        tilt = self.imu.tilt

        # 절대 백스톱: launch+20s면 무조건 낙하산 (아직 안 폈으면)
        if self.mode in (config.MODE_2, config.MODE_3) and not self.para:
            if time.ticks_diff(now, self.launch_t0) >= config.ABS_BACKSTOP_MS:
                print("[백스톱] launch+20s 강제 낙하산")
                self._deploy_para(now, False)
                self.mode = config.MODE_4

        m = self.mode
        if m == config.MODE_0:
            self._mode0()
        elif m == config.MODE_1:
            self._mode1(now)
        elif m == config.MODE_2:
            self._mode2(now, axial, tilt, altitude, baro_ok)
        elif m == config.MODE_3:
            self._mode3(now, axial, tilt)
        elif m == config.MODE_4:
            self._mode4(now, axial, tilt)

    # --- 개별 모드 ---
    def _disc_count(self):
        return (1 if self.umb_safety.disconnected() else 0) + \
               (1 if self.umb_launch.disconnected() else 0)

    def _mode0(self):
        if self._disc_count() >= 1:
            self.mode = config.MODE_1
            print("[MODE1] 엄빌리컬 이탈 감지 (발사 준비)")

    def _mode1(self, now):
        c = self._disc_count()
        if c == 0:
            self.mode = config.MODE_0
            self._both_disc_since = None
            print("[MODE0] 엄빌리컬 재연결 → 지상대기 복귀")
            return
        if c == 2:
            if self._both_disc_since is None:
                self._both_disc_since = now
            elif time.ticks_diff(now, self._both_disc_since) >= config.UMB_DEBOUNCE_MS:
                self.launch_t0 = self._both_disc_since
                self.mode = config.MODE_2
                self._bo_since = None
                self._burnout = False
                self.imu.reset_tilt()
                print("[MODE2] 발사 인식! (1단 비행/점화 대기)")
        else:
            self._both_disc_since = None

    def _mode2(self, now, axial, tilt, alt, baro_ok):
        if not self._burnout and self._burnout_check(axial, now):
            self._burnout = True
            self._burnout_time = now
            print("[감지] 1단 연소종료")

        if self._tilt_over(tilt, now):
            print("[어보트] 기울기 45° 초과 → 점화금지, 낙하산")
            self._deploy_para(now, True)
            self.mode = config.MODE_4
            return

        if not baro_ok:
            if time.ticks_diff(now, self.launch_t0) >= config.BARO_FAIL_PARA_MS:
                print("[기압계고장] 점화없이 launch+15s 낙하산")
                self._deploy_para(now, False)
                self.mode = config.MODE_4
            return

        if alt >= config.IGNITE_ALT_GATE_M:
            cond1 = self._burnout and \
                time.ticks_diff(now, self._burnout_time) >= config.IGNITE_AFTER_BURNOUT_MS
            cond2 = time.ticks_diff(now, self.launch_t0) >= config.IGNITE_AFTER_LAUNCH_MS
            if cond1 or cond2:
                self.ign.on()
                self._ignite_off_at = time.ticks_add(now, config.IGNITE_PULSE_MS)
                self.ignited = True
                self.ignite_t0 = now
                self._bo_since = None
                self._burnout = False
                self.mode = config.MODE_3
                print("[점화] 2단 점화! 릴레이 ON (3초)")

    def _mode3(self, now, axial, tilt):
        if not self.para:
            if not self._burnout and self._burnout_check(axial, now):
                self._burnout = True
                self._burnout_time = now
                print("[감지] 2단 연소종료")

            cond1 = self._burnout and \
                time.ticks_diff(now, self._burnout_time) >= config.PARA_AFTER_BURNOUT_MS
            cond2 = time.ticks_diff(now, self.ignite_t0) >= config.PARA_AFTER_IGNITE_MS
            cond3 = self._tilt_over(tilt, now)
            if cond1 or cond2 or cond3:
                self._deploy_para(now, cond3)
        else:
            if time.ticks_diff(now, self.para_time) >= config.SERVO_SETTLE_MS:
                self.mode = config.MODE_4
                print("[MODE4] 낙하산 정착 완료 → 하강")

    def _mode4(self, now, axial, tilt):
        if not self.cansat and not self.para_by_tilt:
            cond1 = self.ignited and self._burnout and \
                time.ticks_diff(now, self._burnout_time) >= config.CANSAT_AFTER_BURNOUT_MS
            cond2 = self.ignited and \
                time.ticks_diff(now, self.ignite_t0) >= config.CANSAT_AFTER_IGNITE_MS
            cond3 = self.para and \
                time.ticks_diff(now, self.para_time) >= config.CANSAT_AFTER_PARA_MS
            if cond1 or cond2 or cond3:
                self._deploy_cansat()
        # 착지 자동감지는 넣지 않음(하강 중 오판정으로 로깅 조기중단 방지).
        # Core가 500ms마다 flush 하므로 전원 제거 시 최대 0.5초치만 유실.


# ============================================================================
# 부저 유틸
# ============================================================================
def beep(bz, on_ms, off_ms=120, n=1):
    for _ in range(n):
        bz.on(); time.sleep_ms(on_ms)
        bz.off(); time.sleep_ms(off_ms)


def buzzer_pattern(bz, mode, elapsed):
    if mode == config.MODE_0:
        bz.set((elapsed % 1000) < 500)                 # 느린 삐-
    elif mode == config.MODE_1:
        m = elapsed % 1000
        bz.set(m < 100 or (200 <= m < 300))            # 빠른 더블
    elif mode == config.MODE_4:
        bz.set((elapsed % 2000) < 150)                 # 회수 비콘
    else:
        bz.off()                                       # 비행중(2,3) 조용


def calc_altitude(pressure_hpa, sea_level_hpa):
    return 44330.77 * (1.0 - (pressure_hpa / sea_level_hpa) ** 0.1902632)


# ============================================================================
# 메인
# ============================================================================
def main():
    print("\n===== 2단부 에비오닉스 부팅 (단일코어) =====")

    # --- 액추에이터/부저 (boot.py가 이미 안전상태로 둠) ---
    buzzer = Buzzer(config.PIN_BUZZER)
    beep(buzzer, 80)     # ★부팅 확인음: 여기까지 오면 Pico·부저·+5V 정상.
    print("[진단] 부팅 확인음")
    igniter = Igniter(config.PIN_IGNITE)
    s_para = Servo(config.PIN_SERVO1, config.SERVO1_LOCK, config.SERVO1_RELEASE)
    s_can1 = Servo(config.PIN_SERVO2, config.SERVO2_LOCK, config.SERVO2_RELEASE)
    s_can2 = Servo(config.PIN_SERVO3, config.SERVO3_LOCK, config.SERVO3_RELEASE)

    umb_safety = Umbilical(config.PIN_UMB_SAFETY)
    umb_launch = Umbilical(config.PIN_UMB_LAUNCH)

    # --- 저장(SD) + 브라운아웃 복구 ---
    storage = Storage()
    recovery = storage.load_state() if storage.ok else None
    # 복구는 "비행 중 정전"에서만 의미가 있다. 부팅 시 엄빌리컬이 둘 다 연결돼
    # 있으면(=발사대 대기) 새 시작으로 보고 오래된 저장상태를 무시+삭제한다.
    if recovery is not None:
        on_pad = umb_safety.connected() and umb_launch.connected()
        if on_pad or recovery['mode'] not in (config.MODE_2, config.MODE_3, config.MODE_4):
            recovery = None
            storage.clear_state()
            print("[복구] 발사대 대기/무효 → 저장상태 삭제, Mode0 새 시작")
    beep(buzzer, 80); print("[진단] SD 단계 통과")   # 삑 2회째

    # --- 서보 초기 위치 (★한꺼번에 움직이면 5V 돌입이 겹쳐 UBEC가 처짐 → 시차 구동) ---
    if recovery and recovery['para']:
        s_para.release()
    else:
        s_para.lock()
    time.sleep_ms(300)
    if recovery and recovery['cansat']:
        s_can1.release()
    else:
        s_can1.lock()
    time.sleep_ms(300)
    if recovery and recovery['cansat']:
        s_can2.release()
    else:
        s_can2.lock()

    # --- IMU (WT901) ---
    imu = WT901()
    if not imu.health_check(1500):
        print("[IMU] %d 응답없음 → 9600 시도" % config.BAUD_IMU)
        imu.set_baud(9600)
        if imu.health_check(1500):
            print("[IMU] 9600 동작 (WitMotion SW로 115200 재설정 권장)")
        else:
            print("[IMU] ★응답 없음★ 배선/전원 확인")
    beep(buzzer, 80); print("[진단] IMU 단계 통과")   # 삑 3회째

    # --- 기압계 (BMP581) ---
    from machine import I2C, Pin
    bmp = None
    baro_ok = False
    if BMP581 is None:
        print("[BMP581] 라이브러리 없음 → 점화 금지 모드")
    else:
        try:
            i2c = I2C(config.I2C_BMP_ID, sda=Pin(config.PIN_BMP_SDA),
                      scl=Pin(config.PIN_BMP_SCL), freq=config.I2C_BMP_FREQ)
            bmp = BMP581(i2c)
            baro_ok = True
            print("[BMP581] 정상")
        except Exception as e:
            bmp = None
            baro_ok = False
            print("[BMP581] 실패 → 점화 금지 모드:", e)

    if recovery and baro_ok and bmp is not None:
        try:
            bmp.sea_level_pressure = recovery['sea_level_hpa']
            print("[복구] 기준기압 %.2f hPa 복원" % recovery['sea_level_hpa'])
        except Exception:
            pass

    sea_level = bmp.sea_level_pressure if baro_ok else 1013.25
    beep(buzzer, 80); print("[진단] BMP 단계 통과")   # 삑 4회째

    # --- 초기화 완료 부저 ---
    beep(buzzer, 100, 120, 2)
    beep(buzzer, 300)
    print(">>> 초기화 완료. 점화 스위치를 ON 하세요. <<<")

    if storage.ok:
        storage.open_log(header="t_ms,mode,ax,ay,az,gx,gy,gz,mx,my,mz,"
                                "press_hpa,alt_m,tilt_deg,ignited,para,cansat")

    fc = FlightController(imu, s_para, s_can1, s_can2, igniter,
                          umb_safety, umb_launch, recovery=recovery)
    if recovery:
        fc.mode = recovery['mode']

    # ==================================================================
    # 단일코어 슈퍼루프 (한 바퀴를 try/except로 보호)
    # ==================================================================
    boot_t = time.ticks_ms()
    last_log = last_persist = last_baro = last_flush = last_gc = boot_t
    last_reopen = boot_t
    pressure = sea_level
    altitude = 0.0

    while True:
        try:
            now = time.ticks_ms()
            elapsed = time.ticks_diff(now, boot_t)

            imu.update()                       # UART 파싱(+tilt 적분)

            if baro_ok and time.ticks_diff(now, last_baro) >= 20:
                last_baro = now
                try:
                    pressure = bmp.pressure
                    altitude = calc_altitude(pressure, bmp.sea_level_pressure)
                except Exception:
                    pass

            fc.step(now, altitude, baro_ok)    # 결정 로직
            mode = fc.mode

            buzzer_pattern(buzzer, mode, elapsed)

            # SD 9축 로깅
            if storage.ok and time.ticks_diff(now, last_log) >= config.SD_LOG_INTERVAL_MS:
                last_log = now
                a = imu.accel; g = imu.gyro; mg = imu.mag
                storage.log("%d,%d,%.3f,%.3f,%.3f,%.2f,%.2f,%.2f,%d,%d,%d,"
                            "%.2f,%.2f,%.1f,%d,%d,%d" % (
                                now, mode, a[0], a[1], a[2], g[0], g[1], g[2],
                                mg[0], mg[1], mg[2], pressure, altitude, imu.tilt,
                                fc.ignited, fc.para, fc.cansat))

            # 브라운아웃 상태 저장 (비행중)
            if storage.ok and mode in (config.MODE_2, config.MODE_3, config.MODE_4) and \
                    time.ticks_diff(now, last_persist) >= config.PERSIST_INTERVAL_MS:
                last_persist = now
                el = time.ticks_diff(now, fc.launch_t0)
                iel = time.ticks_diff(now, fc.ignite_t0) if fc.ignited else 0
                storage.save_state(mode, el, fc.ignited, iel, fc.para, fc.cansat,
                                   fc.para_by_tilt, altitude,
                                   bmp.sea_level_pressure if baro_ok else sea_level)

            if storage.ok and time.ticks_diff(now, last_flush) >= 500:
                last_flush = now
                storage.flush_log()

            # 2초마다 닫았다 다시 열어 확실히 커밋 (전원 급차단 대비)
            if storage.ok and time.ticks_diff(now, last_reopen) >= 2000:
                last_reopen = now
                storage.reopen_log()

            if time.ticks_diff(now, last_gc) >= 1000:
                last_gc = now
                gc.collect()

            time.sleep_ms(2)

        except Exception as e:
            # 한 바퀴 오류가 전체를 멈추지 못하게. (부저 프리즈 방지)
            print("[루프 오류]", e)
            time.sleep_ms(5)


main()
