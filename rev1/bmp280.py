# BMP280 최소형 마이크로파이썬 드라이버 (복사용)
from machine import I2C
import time

class BMP280:
    def __init__(self, i2c, address=0x76):
        self.i2c = i2c
        self.address = address
        self.dig_T = []
        self.dig_P = []
        try:
            self._read_calibration()
        except:
            pass

    def _read_calibration(self):
        cal = self.i2c.readfrom_mem(self.address, 0x88, 24)
        import struct
        self.dig_T = list(struct.unpack('<Hhh', cal[0:6]))
        if self.dig_T[0] > 32767: self.dig_T[0] -= 65536
        self.dig_P = list(struct.unpack('<Hhhhhhhhh', cal[6:24]))
        if self.dig_P[0] > 32767: self.dig_P[0] -= 65536

    @property
    def pressure(self):
        """기압 데이터 읽기 (Pa 단위)"""
        try:
            self.i2c.writeto_mem(self.address, 0xF4, b'\x2F') # 기압측정 모드 켜기
            time.sleep_ms(10)
            data = self.i2c.readfrom_mem(self.address, 0xF7, 6)
            adc_P = (data[0] << 12) | (data[1] << 4) | (data[2] >> 4)
            adc_T = (data[3] << 12) | (data[4] << 4) | (data[5] >> 4)
            
            # 온도 보상 계산 (기압 계산에 필요)
            var1 = (adc_T / 16384.0 - self.dig_T[0] / 1024.0) * self.dig_T[1]
            var2 = ((adc_T / 131072.0 - self.dig_T[0] / 8192.0) * (adc_T / 131072.0 - self.dig_T[0] / 8192.0)) * self.dig_T[2]
            t_fine = int(var1 + var2)

            # 기압 계산
            var1 = (t_fine / 2.0) - 64000.0
            var2 = var1 * var1 * self.dig_P[5] / 32768.0
            var2 = var2 + var1 * self.dig_P[4] * 2.0
            var2 = (var2 / 4.0) + (self.dig_P[3] * 65536.0)
            var1 = (self.dig_P[2] * var1 * var1 / 524288.0 + self.dig_P[1] * var1) / 524288.0
            var1 = (1.0 + var1 / 32768.0) * self.dig_P[0]
            
            if var1 == 0.0: return 0.0
            p = 1048576.0 - adc_P
            p = (p - (var2 / 4096.0)) * 6250.0 / var1
            var1 = self.dig_P[8] * p * p / 2147483648.0
            var2 = p * self.dig_P[7] / 32768.0
            p = p + (var1 + var2 + self.dig_P[6]) / 16.0
            return p
        except:
            return 0.0