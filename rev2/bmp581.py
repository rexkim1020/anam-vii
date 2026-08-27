"""
MicroPython Driver for the Bosch BMP581 pressure sensor
Standalone version (No dependencies on i2c_helpers)
"""
import time
from micropython import const

WORLD_AVERAGE_SEA_LEVEL_PRESSURE = 1013.25  # International average standard

class BMP581:
    
    """Standalone Driver for the BMP581 Sensor connected over I2C."""

    # Power Modes for BMP581
    STANDBY = const(0x00)
    NORMAL = const(0x01)
    FORCED = const(0x02)
    NON_STOP = const(0x03)
    power_mode_values = (STANDBY, NORMAL, FORCED, NON_STOP)

    # Oversample Rate
    OSR1 = const(0x00)
    OSR2 = const(0x01)
    OSR4 = const(0x02)
    OSR8 = const(0x03)
    OSR16 = const(0x04)
    OSR32 = const(0x05)
    OSR64 = const(0x06)
    OSR128 = const(0x07)

    pressure_oversample_rate_values = (OSR1, OSR2, OSR4, OSR8, OSR16, OSR32, OSR64, OSR128)
    temperature_oversample_rate_values = (OSR1, OSR2, OSR4, OSR8, OSR16, OSR32, OSR64, OSR128)

    # IIR Filters Coefficients
    COEF_0 = const(0x00)
    COEF_1 = const(0x01)
    COEF_3 = const(0x02)
    COEF_7 = const(0x03)
    COEF_15 = const(0x04)
    COEF_31 = const(0x05)
    COEF_63 = const(0x06)
    COEF_127 = const(0x07)
    iir_coefficient_values = (COEF_0, COEF_1, COEF_3, COEF_7, COEF_15, COEF_31, COEF_63, COEF_127)

    BMP581_I2C_ADDRESS_DEFAULT = 0x47
    BMP581_I2C_ADDRESS_SECONDARY = 0x46

    # ---------------------------------------------------------
    # [수정된 부분] 
    # 마이크로파이썬 AttributeError 버그 해결을 위해 const() 제거
    # ---------------------------------------------------------
    _REG_WHOAMI = 0x01
    _REG_DATA_TEMP = 0x1D
    _REG_DATA_PRESS = 0x20
    _REG_INT_STATUS = 0x27
    _REG_DSP_CONFIG = 0x30
    _REG_DSP_IIR = 0x31
    _REG_OSR_CONF = 0x36
    _REG_ODR_CONFIG = 0x37
    _REG_CMD = 0x7E

    _SOFTRESET_CMD = 0xB6
    # ---------------------------------------------------------

    def __init__(self, i2c, address: int = None) -> None:
        time.sleep_ms(3)  # t_powup done in 2ms

        if address is None:
            if self._check_address(i2c, self.BMP581_I2C_ADDRESS_DEFAULT):
                address = self.BMP581_I2C_ADDRESS_DEFAULT
            elif self._check_address(i2c, self.BMP581_I2C_ADDRESS_SECONDARY):
                address = self.BMP581_I2C_ADDRESS_SECONDARY
            else:
                raise RuntimeError("BMP581 sensor not found at expected I2C address (0x47, 0x46).")
        else:
            if not self._check_address(i2c, address):
                raise RuntimeError(f"BMP581 sensor not found at specified I2C address ({hex(address)}).")

        self._i2c = i2c
        self._address = address

        if self._read_device_id() != 0x50:
            raise RuntimeError("Failed to find the BMP581 sensor (Invalid Chip ID)")

        self._soft_reset()
        time.sleep_ms(5)

        # Initialize configurations
        self._power_mode = self.STANDBY
        time.sleep_ms(5)
        self._pressure_enabled = True
        self._output_data_rate = 0
        self._temperature_oversample_rate = self.OSR1
        self._pressure_oversample_rate = self.OSR1
        self._iir_coefficient = self.COEF_0
        self._iir_temp_coefficient = self.COEF_0
        
        self._power_mode = self.NORMAL
        time.sleep_ms(5)

        self.sea_level_pressure = WORLD_AVERAGE_SEA_LEVEL_PRESSURE
        
        # [추가된 부분] 센서 초기화 완료 후 현재 기압을 0m 기준으로 영점 조절
        self._calibrate_zero_altitude()

    # --- 추가된 함수: 영점 조절 (Tare) ---
    def _calibrate_zero_altitude(self):
        """부팅 시점의 기압을 여러 번 측정해 평균을 내고, 이를 고도 0m의 기준으로 삼습니다."""
        print("[BMP581] 초기 고도 영점(Tare) 조절 중...")
        
        # 센서 전원 인가 직후의 불안정한 쓰레기값을 5번 정도 버림
        for _ in range(5):
            _ = self.pressure
            time.sleep_ms(20)
            
        sum_pressure = 0.0
        samples = 20
        # 50ms 간격으로 20번(총 1초) 측정하여 기압 노이즈 상쇄
        for _ in range(samples):
            sum_pressure += self.pressure
            time.sleep_ms(50)
            
        self.sea_level_pressure = sum_pressure / samples
        print(f"[BMP581] 영점 조절 완료. 현재 기압({self.sea_level_pressure:.2f} hPa)을 0m로 설정.")

    # --- 추가된 함수: main.py 연동용 ---
    def get_all(self):
        """메인 루프에서 고도, 기압, 온도를 한 번에 튜플로 반환하는 헬퍼 함수"""
        return self.altitude, self.pressure, self.temperature

    # --- I2C Helper Methods ---
    def _check_address(self, i2c, address: int) -> bool:
        try:
            i2c.writeto(address, b"")
            return True
        except OSError:
            return False

    def _read_byte(self, reg: int) -> int:
        return self._i2c.readfrom_mem(self._address, reg, 1)[0]

    def _write_byte(self, reg: int, val: int):
        self._i2c.writeto_mem(self._address, reg, bytes([val]))

    def _read_bits(self, reg: int, mask: int, shift: int) -> int:
        val = self._read_byte(reg)
        return (val & mask) >> shift

    def _write_bits(self, reg: int, val: int, mask: int, shift: int):
        current = self._read_byte(reg)
        current &= ~mask
        current |= (val << shift) & mask
        self._write_byte(reg, current)

    def _read_24bit(self, reg: int) -> int:
        data = self._i2c.readfrom_mem(self._address, reg, 3)
        return data[0] | (data[1] << 8) | (data[2] << 16)

    # --- Internal Register Properties ---
    def _read_device_id(self) -> int:
        return self._read_byte(self._REG_WHOAMI)

    def _soft_reset(self):
        self._write_byte(self._REG_CMD, self._SOFTRESET_CMD)

    @property
    def _power_mode(self) -> int:
        return self._read_bits(self._REG_ODR_CONFIG, 0x03, 0)

    @_power_mode.setter
    def _power_mode(self, val: int):
        self._write_bits(self._REG_ODR_CONFIG, val, 0x03, 0)

    @property
    def _output_data_rate(self) -> int:
        return self._read_bits(self._REG_ODR_CONFIG, 0x7C, 2)

    @_output_data_rate.setter
    def _output_data_rate(self, val: int):
        self._write_bits(self._REG_ODR_CONFIG, val, 0x7C, 2)

    @property
    def _temperature_oversample_rate(self) -> int:
        return self._read_bits(self._REG_OSR_CONF, 0x07, 0)

    @_temperature_oversample_rate.setter
    def _temperature_oversample_rate(self, val: int):
        self._write_bits(self._REG_OSR_CONF, val, 0x07, 0)

    @property
    def _pressure_oversample_rate(self) -> int:
        return self._read_bits(self._REG_OSR_CONF, 0x38, 3)

    @_pressure_oversample_rate.setter
    def _pressure_oversample_rate(self, val: int):
        self._write_bits(self._REG_OSR_CONF, val, 0x38, 3)

    @property
    def _pressure_enabled(self) -> bool:
        return bool(self._read_bits(self._REG_OSR_CONF, 0x40, 6))

    @_pressure_enabled.setter
    def _pressure_enabled(self, val: bool):
        self._write_bits(self._REG_OSR_CONF, int(val), 0x40, 6)

    @property
    def _iir_coefficient(self) -> int:
        return self._read_bits(self._REG_DSP_IIR, 0x38, 3)

    @_iir_coefficient.setter
    def _iir_coefficient(self, val: int):
        self._write_bits(self._REG_DSP_IIR, val, 0x38, 3)

    @property
    def _iir_temp_coefficient(self) -> int:
        return self._read_bits(self._REG_DSP_IIR, 0x07, 0)

    @_iir_temp_coefficient.setter
    def _iir_temp_coefficient(self, val: int):
        self._write_bits(self._REG_DSP_IIR, val, 0x07, 0)

    # --- Public API Properties ---
    @property
    def config(self):
        # MicroPython 호환: f-string '=' 셀프도큐먼트 표기 제거 (import 실패 방지)
        print("address =", hex(self._address))
        print("device_id =", hex(self._read_device_id()))
        print("power_mode =", self.power_mode)
        print("pressure_oversample_rate =", self.pressure_oversample_rate)
        print("temperature_oversample_rate =", self.temperature_oversample_rate)
        print("iir_coefficient =", self.iir_coefficient)
        print("sea_level_pressure =", self.sea_level_pressure)
        print("pressure =", self.pressure, "hPa")
        print("temperature =", self.temperature, "C")
        print("altitude =", self.altitude, "m")

    @property
    def power_mode(self) -> str:
        values = ("STANDBY", "NORMAL", "FORCED", "NON_STOP",)
        return values[self._power_mode]

    @power_mode.setter
    def power_mode(self, value: int) -> None:
        if value not in self.power_mode_values:
            raise ValueError("Value must be a valid power_mode setting: STANDBY,NORMAL,FORCED,NON_STOP")
        self._power_mode = value

    @property
    def pressure_oversample_rate(self) -> str:
        string_name = ("OSR1", "OSR2", "OSR4", "OSR8", "OSR16", "OSR32", "OSR64", "OSR128",)
        return string_name[self._pressure_oversample_rate]

    @pressure_oversample_rate.setter
    def pressure_oversample_rate(self, value: int) -> None:
        if value not in self.pressure_oversample_rate_values:
            raise ValueError("Value must be a valid pressure_oversample_rate: OSR1 to OSR128")
        self._pressure_oversample_rate = value

    @property
    def temperature_oversample_rate(self) -> str:
        string_name = ("OSR1", "OSR2", "OSR4", "OSR8", "OSR16", "OSR32", "OSR64", "OSR128",)
        return string_name[self._temperature_oversample_rate]

    @temperature_oversample_rate.setter
    def temperature_oversample_rate(self, value: int) -> None:
        if value not in self.temperature_oversample_rate_values:
            raise ValueError("Value must be a valid temperature_oversample_rate: OSR1 to OSR128")
        self._temperature_oversample_rate = value

    @staticmethod
    def _twos_comp(val: int, bits: int) -> int:
        if val & (1 << (bits - 1)) != 0:
            return val - (1 << bits)
        return val

    @property
    def temperature(self) -> float:
        raw_temp = self._read_24bit(self._REG_DATA_TEMP)
        return self._twos_comp(raw_temp, 24) / 65536.0

    @property
    def pressure(self) -> float:
        raw_pressure = self._read_24bit(self._REG_DATA_PRESS)
        return self._twos_comp(raw_pressure, 24) / 64.0 / 100.0

    @property
    def altitude(self) -> float:
        altitude = 44330.77 * (
                1.0 - ((self.pressure / self.sea_level_pressure) ** 0.1902632)
        )
        return altitude

    @altitude.setter
    def altitude(self, value: float) -> None:
        self.sea_level_pressure = self.pressure / (1.0 - value / 44330.77) ** (1 / 0.1902632)

    @property
    def sea_level_pressure(self) -> float:
        return self._sea_level_pressure

    @sea_level_pressure.setter
    def sea_level_pressure(self, value: float) -> None:
        self._sea_level_pressure = value

    @property
    def iir_coefficient(self) -> str:
        values = ("COEF_0", "COEF_1", "COEF_3", "COEF_7", "COEF_15", "COEF_31", "COEF_63", "COEF_127",)
        return values[self._iir_coefficient]

    @iir_coefficient.setter
    def iir_coefficient(self, value: int) -> None:
        if value not in self.iir_coefficient_values:
            raise ValueError("Value must be a valid iir_coefficients: COEF_0 to COEF_127")

        original_mode = self._power_mode
        if original_mode != self.STANDBY:
            self.power_mode = self.STANDBY
        
        self._iir_coefficient = value
        self._iir_temp_coefficient = value
        self.power_mode = original_mode

    @property
    def output_data_rate(self) -> int:
        return self._output_data_rate

    @output_data_rate.setter
    def output_data_rate(self, value: int) -> None:
        if value not in range(0, 32, 1):
            raise ValueError("Value must be a valid output_data_rate setting: 0 to 32")
        self._output_data_rate = value