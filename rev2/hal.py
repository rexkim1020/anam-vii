# ============================================================================
# hal.py  —  하드웨어 추상화 계층 (Hardware Abstraction Layer)
# ----------------------------------------------------------------------------
# 이 파일의 유일한 목적: "6N137 반전"과 "액티브 로우"를 여기 한 곳에 가둔다.
# 그러면 상위 로직(state machine)은 servo.release() / igniter.fire() 처럼
# "의도 그대로" 호출하면 되고, 반전 실수를 원천 차단한다.
# ============================================================================
from machine import Pin, PWM
import config


class Servo:
    """
    6N137 반전 옵토 뒤에 달린 서보.

      Pico GPIO   --271R-->  6N137 LED  ==>  옵토출력  -->  서보 신호선
        HIGH                    ON              LOW           (펄스 없음)
        LOW                     OFF             HIGH          (펄스)

    즉 GPIO에서 내보내는 파형이 서보에 그대로 반전되어 도달한다.
    표준 서보는 "양(+) 펄스 1~2ms"를 원하므로, GPIO에는 그 반전인
    "HIGH 베이스라인 + 짧은 LOW 펄스"를 내야 한다.  ->  _write_us()에서 반전 처리.
    """

    def __init__(self, gpio, lock_angle, release_angle,
                 min_us=config.SERVO_MIN_US, max_us=config.SERVO_MAX_US):
        self._pwm = PWM(Pin(gpio))
        self._pwm.freq(config.SERVO_FREQ)
        self._period_us = 1_000_000 // config.SERVO_FREQ
        self._min_us = min_us
        self._max_us = max_us
        self.lock_angle = lock_angle
        self.release_angle = release_angle
        self.angle = None
        # PWM 생성 직후 기본 듀티(0)는 반전상 서보신호 HIGH가 된다.
        # boot.py의 안전상태(서보신호 LOW=무펄스)를 유지하도록 즉시 idle.
        self.idle()

    def _write_us(self, pulse_us):
        """서보가 받길 원하는 HIGH 펄스폭(pulse_us)을 반전해서 GPIO에 낸다."""
        if pulse_us < 0:
            pulse_us = 0
        elif pulse_us > self._period_us:
            pulse_us = self._period_us
        # GPIO HIGH 비율 = (주기 - 원하는펄스) / 주기   ← 반전의 핵심
        high_us = self._period_us - pulse_us
        duty = int(high_us * 65535 // self._period_us)
        self._pwm.duty_u16(duty)

    def write_angle(self, angle):
        if angle < 0:
            angle = 0
        elif angle > 180:
            angle = 180
        self.angle = angle
        span = self._max_us - self._min_us
        us = self._min_us + span * angle / 180.0
        self._write_us(us)

    def lock(self):
        """평상시 잠금각으로. (부팅 초기화 시 호출)"""
        self.write_angle(self.lock_angle)

    def release(self):
        """사출각으로. 이후 계속 이 각을 유지한다(hold)."""
        self.write_angle(self.release_angle)

    def idle(self):
        """
        GPIO 상시 HIGH -> 서보신호 무펄스 -> 서보 림프(무동작).
        ※ 사출 유지에는 쓰지 말 것. 안전 대기 용도만.
        """
        self._pwm.duty_u16(65535)


class Igniter:
    """
    점화 릴레이 구동선(GP27).  6N137 반전 때문에 '액티브 로우'다.

      GP27 HIGH -> 옵토출력 LOW -> Q2 OFF -> 릴레이 OFF  = 안전(OFF)
      GP27 LOW  -> 옵토출력 HIGH-> Q2 ON  -> 릴레이 ON

    생성 즉시 HIGH(OFF)로 확정한다.
    """

    def __init__(self, gpio):
        self._pin = Pin(gpio, Pin.OUT, value=1)   # 즉시 OFF(안전)

    def off(self):
        self._pin.value(1)

    def on(self):
        self._pin.value(0)

    def is_on(self):
        return self._pin.value() == 0


class Buzzer:
    """부저(2N3904). High=소리."""

    def __init__(self, gpio):
        self._pin = Pin(gpio, Pin.OUT, value=0)

    def on(self):
        self._pin.value(1)

    def off(self):
        self._pin.value(0)

    def set(self, on):
        self._pin.value(1 if on else 0)


class Umbilical:
    """
    엄빌리컬 감지 입력. 내부 풀업.
      연결됨  -> GND로 당겨져 0
      분리됨  -> 풀업으로 1
    connected() 가 True면 꽂혀 있는 것.
    """

    def __init__(self, gpio):
        self._pin = Pin(gpio, Pin.IN, Pin.PULL_UP)

    def connected(self):
        return self._pin.value() == 0

    def disconnected(self):
        return self._pin.value() == 1
