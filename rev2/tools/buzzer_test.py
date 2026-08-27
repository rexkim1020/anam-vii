# ============================================================================
# buzzer_test.py  —  부저 GP20 제어 테스트
# ----------------------------------------------------------------------------
# ※ 주의: 지금 예비기판에서 "계속 울리는 삐"는 하드웨어(솔더 브릿지)라
#   이 코드로는 못 끕니다. 이 코드는 GP20(코드가 제어하는 경로)만 켜고 끕니다.
#   value(0)인데도 소리가 남으면 = 하드웨어 문제(브릿지 제거 필요).
#
# 사용법: main 멈추고(Thonny 정지) REPL에서
#   import buzzer_test        # 불러오면서 GP20을 0(끔)으로
#   buzzer_test.on()          # GP20=1 (부저 ON)
#   buzzer_test.off()         # GP20=0 (부저 OFF)
#   buzzer_test.beep(3)       # 3번 삑삑삑
# ============================================================================
from machine import Pin
import time

b = Pin(20, Pin.OUT)


def off():
    b.value(0)
    print("GP20=0 (부저 OFF — 코드 경로)")


def on():
    b.value(1)
    print("GP20=1 (부저 ON)")


def beep(n=3, on_ms=150, off_ms=150):
    for _ in range(n):
        b.value(1)
        time.sleep_ms(on_ms)
        b.value(0)
        time.sleep_ms(off_ms)
    print("beep x%d 완료" % n)


off()   # 불러오는 즉시 GP20을 끈다
