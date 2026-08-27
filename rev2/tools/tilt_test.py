# ============================================================================
# tilt_test.py  —  tilt 라이브 확인 (전방향)
# ----------------------------------------------------------------------------
# Thonny에서 ▶Run(F5) 하고 셸을 보면서:
#   1) 처음 2초 = 보드 수직·정지 (tilt 0으로 리셋)
#   2) 그다음 여러 방향으로 기울여보며 tilt 값 관찰
#      - 앞뒤로 기울여도, 좌우로 기울여도 tilt가 오르면 = 전방향 정상
#      - 45도 넘으면 "<<< 45도 초과!" 표시 (= 낙하산 트리거 조건)
#   3) 멈추려면 Thonny 정지(■) 버튼
# ============================================================================
from wt901 import WT901
import time

imu = WT901()
if not imu.health_check(1500):
    imu.set_baud(9600)
    imu.health_check(1500)

print(">> 2초 수직/정지 유지 (tilt 리셋) <<")
imu.reset_tilt()
t0 = time.ticks_ms()
while time.ticks_diff(time.ticks_ms(), t0) < 2000:
    imu.update()
    time.sleep_ms(15)

print(">> 이제 여러 방향으로 기울여보세요 (정지=■) <<")
last = time.ticks_ms()
while True:
    imu.update()
    now = time.ticks_ms()
    if time.ticks_diff(now, last) >= 300:
        last = now
        mark = "  <<< 45도 초과! (낙하산 트리거)" if imu.tilt > 45.0 else ""
        print("tilt=%5.1f도 | accel X=%+.2f Y=%+.2f Z=%+.2f%s" % (
            imu.tilt, imu.accel[0], imu.accel[1], imu.accel[2], mark))
    time.sleep_ms(15)
