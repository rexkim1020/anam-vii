# ============================================================================
# servo_test.py  —  서보 1/2/3 각도 "개별" 테스트 (6N137 반전 반영)
# ----------------------------------------------------------------------------
# 준비:
#   · main.py 정지 (Thonny 빨간 ■ 정지 버튼)
#   · 5V(UBEC) 켜져 있어야 서보가 실제로 움직임
#   · 피코에 hal.py, config.py 와 이 파일이 있어야 함
#
# 사용법 A — 대화형(추천): Thonny에서 이 파일 열고 ▶Run(F5)
#     서보번호 각도> 1 90      → SERVO1을 90도
#     서보번호 각도> 2 120     → SERVO2를 120도
#     서보번호 각도> s 3       → SERVO3 0~180 훑기
#     서보번호 각도> q         → 종료
#
# 사용법 B — REPL에서 직접:
#     >>> import servo_test
#     >>> servo_test.set(1, 90)
#     >>> servo_test.sweep(3)
#     >>> servo_test.idle(2)
#
# 여기서 찾은 각도를 config.py의
#   SERVO1_LOCK / SERVO1_RELEASE, SERVO2_*, SERVO3_* 에 넣으면 비행코드에 반영됨.
#   (펄스폭이 config.SERVO_MIN_US~MAX_US로 동일해서 각도 매핑이 그대로 유지됨)
# ============================================================================
from hal import Servo
import config
import time

# 테스트는 0~180 풀레인지로 생성 (lock/release 값은 여기선 안 씀)
S = {
    1: Servo(config.PIN_SERVO1, 0, 180),   # GP26  낙하산(para)
    2: Servo(config.PIN_SERVO2, 0, 180),   # GP22  캔위성
    3: Servo(config.PIN_SERVO3, 0, 180),   # GP21  캔위성
}


def set(n, angle):
    """서보 n(1/2/3)을 angle(0~180)도로 이동."""
    n = int(n)
    if n not in S:
        print("서보 번호는 1, 2, 3 중 하나")
        return
    a = int(angle)
    if a < 0:
        a = 0
    elif a > 180:
        a = 180
    S[n].write_angle(a)
    print("SERVO%d -> %d도" % (n, a))


def sweep(n, step=15, dwell=0.6):
    """서보 n을 0~180 천천히 훑기 (움직임·방향·물리 한계 확인)."""
    n = int(n)
    if n not in S:
        print("서보 번호는 1, 2, 3")
        return
    for a in range(0, 181, step):
        S[n].write_angle(a)
        print("SERVO%d -> %d도" % (n, a))
        time.sleep(dwell)


def idle(n):
    """서보 n 무펄스(림프)."""
    S[int(n)].idle()
    print("SERVO%d 무펄스(림프)" % int(n))


def run():
    """대화형: '<번호> <각도>' 입력하면 이동. 's <번호>'=훑기, 'q'=종료."""
    print("== 서보 각도 테스트 ==")
    print("입력 예:  1 90 (서보1을 90도) /  s 2 (서보2 훑기) /  q (종료)")
    while True:
        try:
            line = input("서보번호 각도> ").strip()
        except (KeyboardInterrupt, EOFError):
            print("\n종료")
            break
        if not line:
            continue
        if line in ("q", "quit", "exit"):
            print("종료")
            break
        parts = line.split()
        if parts[0] in ("s", "sweep") and len(parts) >= 2:
            sweep(parts[1])
            continue
        if len(parts) < 2:
            print("형식: <서보번호> <각도>   예) 2 120")
            continue
        try:
            set(int(parts[0]), int(parts[1]))
        except ValueError:
            print("숫자로 입력하세요. 예) 1 90")


# 파일을 직접 Run(F5)하면 대화형 시작
if __name__ == "__main__":
    run()
