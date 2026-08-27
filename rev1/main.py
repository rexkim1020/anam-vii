import machine
import time
import struct
import os

# ====================================================================
# [1] 하드웨어 핀 및 통신 설정
# ====================================================================
umb_safety = machine.Pin(19, machine.Pin.IN, machine.Pin.PULL_UP)
umb_launch = machine.Pin(18, machine.Pin.IN, machine.Pin.PULL_UP)

relay_ignite = machine.Pin(27, machine.Pin.OUT, value=0)
servo_para = machine.PWM(machine.Pin(26))    
servo_cansat1 = machine.PWM(machine.Pin(15)) 
servo_cansat2 = machine.PWM(machine.Pin(22)) 

servo_para.freq(50)
servo_cansat1.freq(50)
servo_cansat2.freq(50)

buzzer = machine.Pin(20, machine.Pin.OUT, value=0)

# 센서 통신 버스
uart_imu = machine.UART(0, baudrate=115200, tx=machine.Pin(0), rx=machine.Pin(1)) 
i2c_bus = machine.I2C(1, sda=machine.Pin(2), scl=machine.Pin(3), freq=400000)     

# SD 카드 SPI 설정 (팀원 배선 일치)
spi_sd = machine.SPI(1, baudrate=4000000, sck=machine.Pin(10), mosi=machine.Pin(11), miso=machine.Pin(12))
sd_cs = machine.Pin(13, machine.Pin.OUT, value=1)

# ====================================================================
# [2] 전역 변수 및 파라미터 기본값
# ====================================================================
PARA_LOCK = 70;      PARA_RELEASE = 170
CAN1_LOCK = 80;      CAN1_RELEASE = 180
CAN2_LOCK = 65;      CAN2_RELEASE = 0

STAGE = 1            
start_time = time.ticks_ms()
last_print_time = 0

uart_buffer = bytearray()
x_accel, y_accel, z_accel = 0.0, 0.0, 0.0
pressure = 0.0

# 비행 시퀀스 상태 및 시간 기록 변수
time_stage3_launch = 0
time_stage3_burnout = 0
time_stage4_ignite = 0
time_stage4_burnout = 0
time_para_deployed = 0

stage3_burnout_detected = False
stage4_burnout_detected = False
para_deployed = False
cansat_deployed = False

# ====================================================================
# [3] 내부 함수 (마이크로파이썬 호환 패킷 처리)
# ====================================================================
def set_servo(servo, angle):
    duty = int((angle / 180.0) * 6554 + 1638)
    servo.duty_u16(duty)

def parse_wt901():
    global uart_buffer, x_accel, y_accel, z_accel
    while uart_imu.any():
        uart_buffer += uart_imu.read(uart_imu.any())
    while len(uart_buffer) >= 11:
        if uart_buffer[0] != 0x55:
            uart_buffer = uart_buffer[1:] 
            continue
        if uart_buffer[1] == 0x51:
            raw_x, raw_y, raw_z = struct.unpack('<hhh', uart_buffer[2:8])
            x_accel = (raw_x / 32768.0) * 16.0
            y_accel = (raw_y / 32768.0) * 16.0
            z_accel = (raw_z / 32768.0) * 16.0
            uart_buffer = uart_buffer[11:]
        else:
            uart_buffer = uart_buffer[11:]

# ====================================================================
# [4] 하드웨어 초기화 및 연결 진단
# ====================================================================
set_servo(servo_para, PARA_LOCK)
set_servo(servo_cansat1, CAN1_LOCK)
set_servo(servo_cansat2, CAN2_LOCK)
relay_ignite.value(0)

print("\n==================================================")
print("🔍 [지상 검증] 에비오닉스 전체 부품 연결 진단 시작")
print("==================================================")
time.sleep_ms(300)

bmp_ready = False
imu_ready = False
sd_ready = False

# 1. BMP280 진단
try:
    import bmp280
    bmp = bmp280.BMP280(i2c_bus)
    test_p = bmp.pressure
    bmp_ready = True
    print("✅ 1. BMP280 기압계 연결 성공!")
except Exception as e:
    print("❌ 1. BMP280 기압계 연결 실패:", e)

# 2. WT901 IMU 진단
diagnostic_timeout = time.ticks_ms()
while time.ticks_diff(time.ticks_ms(), diagnostic_timeout) < 2000:
    if uart_imu.any():
        parse_wt901()
        if z_accel != 0.0:
            imu_ready = True
            break
    time.sleep_ms(10)

if imu_ready:
    print("✅ 2. WT901 IMU 연결 성공!")
else:
    print("❌ 2. WT901 IMU 연결 실패!")

# 3. SD 카드 및 로깅 파일 세팅 (팀원 코드 포맷 융합)
LOG_PATH = "/sd/flight_log.csv"
try:
    import sdcard
    sd = sdcard.SDCard(spi_sd, sd_cs)
    vfs = os.VfsFat(sd)
    os.mount(vfs, "/sd")
    
    write_header = True
    try:
        if os.stat(LOG_PATH)[6] > 0:
            write_header = False
    except OSError:
        pass

    log_file = open(LOG_PATH, "a")
    if write_header:
        # 엑셀에서 보기 편하게 헤더 작성
        log_file.write("t_ms,stage,pressure_pa,acc_x,acc_y,acc_z\n")
        log_file.flush()

    sd_ready = True
    print(f"✅ 3. SD 카드 마운트 및 로그 파일({LOG_PATH}) 준비 완료!")
except Exception as e:
    print("❌ 3. SD 카드 준비 실패:", e)

print("--------------------------------------------------")

# 4. 최종 결과 판정 게이트
if bmp_ready and imu_ready and sd_ready:
    print("🌟 [진단 합격] 필수 센서 및 SD카드 정상! Stage 1 시작.")
    print("👉 현재 상태: 엄빌리컬 2개 연결됨 (발사 대기)")
    print("==================================================\n")
    buzzer.value(1); time.sleep_ms(100); buzzer.value(0); time.sleep_ms(100)
    buzzer.value(1); time.sleep_ms(100); buzzer.value(0); time.sleep_ms(100)
    buzzer.value(1); time.sleep_ms(300); buzzer.value(0)
else:
    print("🚨 [진단 불합격] 에러 발생! 배선을 점검하세요.")
    for _ in range(5):
        buzzer.value(1); time.sleep_ms(60); buzzer.value(0); time.sleep_ms(60)
    raise SystemExit 

# ====================================================================
# [5] 메인 비행 검증 루프
# ====================================================================
# 로깅 설정 (팀원 코드 기반)
LOG_INTERVAL_MS = 20  # 로깅 간격 20ms (50Hz)
FLUSH_EVERY = 10      # 10줄마다 SD카드에 물리적 저장(flush)
log_count = 0
last_log_time = time.ticks_ms()

while True:
    current_time = time.ticks_ms()
    elapsed_time = time.ticks_diff(current_time, start_time)

    # WT901 데이터는 버퍼가 넘치지 않게 최대한 자주(루프마다) 읽어옴
    parse_wt901()

    # --- [데이터 로깅 파트] 50Hz (20ms) 주기로 실행 ---
    if time.ticks_diff(current_time, last_log_time) >= LOG_INTERVAL_MS:
        last_log_time = current_time
        
        if bmp_ready:
            pressure = bmp.pressure

        # STAGE 2 이상부터 SD 카드에 한 줄씩 기록
        if STAGE >= 2 and sd_ready:
            # 팀원 코드의 형식대로 CSV 라인 생성
            line = f"{elapsed_time},{STAGE},{pressure:.2f},{x_accel:.2f},{y_accel:.2f},{z_accel:.2f}\n"
            try:
                log_file.write(line)
                log_count += 1
                
                # 10줄마다 flush()해서 갑자기 전원이 끊겨도 기록 보존
                if log_count % FLUSH_EVERY == 0:
                    log_file.flush()
            except Exception as e:
                pass # 비행 중 디스크 쓰기 오류로 인한 추락 방지

    # --- [화면 출력 파트] 500ms (0.5초) 주기로 실행 ---
    if time.ticks_diff(current_time, last_print_time) >= 500:
        last_print_time = current_time
        if STAGE == 1:
            print(f"[{elapsed_time:06d}ms] 현재상태: STAGE 1 (발사 대기) | Safety핀: {umb_safety.value()} | Launch핀: {umb_launch.value()}")
        else:
            print(f"[{elapsed_time:06d}ms] STAGE {STAGE} | Z: {z_accel:.2f}g | P: {pressure:.1f}Pa")

    # ----------------------------------------------------------------
    # [6] 비행 시퀀스 상태 제어 파트 (기존 로직 유지)
    # ----------------------------------------------------------------
    if STAGE == 1:
        if (elapsed_time % 1000) < 500:
            buzzer.value(1)
        else:
            buzzer.value(0)
            
        if umb_safety.value() == 1:
            print("\n--------------------------------------------------")
            print("▶ [이벤트] Safety 핀 분리 감지! 센서 데이터 출력을 개시합니다.")
            print("▶ [변경] STAGE 2 (발사 준비 단계) 진입.")
            print("--------------------------------------------------\n")
            STAGE = 2

    elif STAGE == 2:
        mod_time = elapsed_time % 1000
        if mod_time < 100 or (200 <= mod_time < 300):
            buzzer.value(1)
        else:
            buzzer.value(0)
            
        if umb_launch.value() == 1:
            print("\n==================================================")
            print("🚀🚀🚀 [이벤트] Launch 핀 최종 분리 확인!!! 🚀🚀🚀")
            print("🚀🚀🚀 STAGE 3 (발사 및 이륙 단계) 진입 완료! 🚀🚀🚀")
            print("==================================================")
            print("▶ 시스템 조치: 발사 부저 즉시 해제 및 가속도 모니터링 유지.\n")
            buzzer.value(0) 
            STAGE = 3
            time_stage3_launch = current_time

    # ■ STAGE 3: 발사 및 1단 비행
    elif STAGE == 3:
        time_since_launch = time.ticks_diff(current_time, time_stage3_launch)
        
        if not stage3_burnout_detected and z_accel <= -1.0:
            stage3_burnout_detected = True
            time_stage3_burnout = current_time
            print(f"📉 [감지] 1단 연소 종료 (T+{time_since_launch/1000:.1f}s)")

        cond_ignite_1 = stage3_burnout_detected and time.ticks_diff(current_time, time_stage3_burnout) >= 1000
        cond_ignite_2 = time_since_launch >= 8000
        
        if cond_ignite_1 or cond_ignite_2:
            print(f"🔥 [STAGE 4] 2단부 점화! 릴레이 ON")
            relay_ignite.value(1)
            STAGE = 4
            time_stage4_ignite = current_time

    # ■ STAGE 4: 2단부 점화
    elif STAGE == 4:
        time_since_ignite = time.ticks_diff(current_time, time_stage4_ignite)
        if time_since_ignite >= 1000:
            relay_ignite.value(0)
            STAGE = 5

    # ■ STAGE 5: 2단 상승 및 사출
    elif STAGE == 5:
        time_since_ignite = time.ticks_diff(current_time, time_stage4_ignite)
        
        if not stage4_burnout_detected and time_since_ignite > 1000 and z_accel <= -1.0:
            stage4_burnout_detected = True
            time_stage4_burnout = current_time
            print(f"📉 [감지] 2단 연소 종료 (IGNITE+{time_since_ignite/1000:.1f}s)")

        # --- [사출 1] 2단부 본체 낙하산 ---
        if not para_deployed:
            cond_para_1 = stage4_burnout_detected and time.ticks_diff(current_time, time_stage4_burnout) >= 3000
            cond_para_2 = time_since_ignite >= 9000
            
            if cond_para_1 or cond_para_2:
                print("🪂 [사출] 2단부 낙하산 전개! (SERVO1 작동)")
                set_servo(servo_para, PARA_RELEASE)
                para_deployed = True
                time_para_deployed = current_time

        # --- [사출 2] 캔위성 낙하산 ---
        if not cansat_deployed:
            cond_can_1 = stage4_burnout_detected and time.ticks_diff(current_time, time_stage4_burnout) >= 4000
            cond_can_2 = time_since_ignite >= 10000
            cond_can_3 = para_deployed and time.ticks_diff(current_time, time_para_deployed) >= 2000
            
            if cond_can_1 or cond_can_2 or cond_can_3:
                print("🛰️ [사출] 캔위성 사출! (SERVO2 & SERVO3 개별 각도 구동)")
                set_servo(servo_cansat1, CAN1_RELEASE) 
                set_servo(servo_cansat2, CAN2_RELEASE) 
                cansat_deployed = True

    # 루프를 너무 빠르게 돌리지 않도록 (2ms 휴식)
    time.sleep_ms(2)