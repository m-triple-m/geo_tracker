"""
MPU6050 MicroPython Driver for ESP32
Communicates over I2C
"""

import time
from machine import I2C

# MPU6050 I2C address (AD0 low = 0x68, AD0 high = 0x69)
MPU6050_ADDR = 0x68

# Register addresses
PWR_MGMT_1   = 0x6B
SMPLRT_DIV   = 0x19
CONFIG       = 0x1A
GYRO_CONFIG  = 0x1B
ACCEL_CONFIG = 0x1C
INT_ENABLE   = 0x38
ACCEL_XOUT_H = 0x3B
ACCEL_YOUT_H = 0x3D
ACCEL_ZOUT_H = 0x3F
TEMP_OUT_H   = 0x41
GYRO_XOUT_H  = 0x43
GYRO_YOUT_H  = 0x45
GYRO_ZOUT_H  = 0x47
WHO_AM_I     = 0x75

# Sensitivity scale factors
ACCEL_SCALE = {
    0: 16384.0,   # ±2g
    1: 8192.0,    # ±4g
    2: 4096.0,    # ±8g
    3: 2048.0,    # ±16g
}

GYRO_SCALE = {
    0: 131.0,     # ±250 °/s
    1: 65.5,      # ±500 °/s
    2: 32.8,      # ±1000 °/s
    3: 16.4,      # ±2000 °/s
}


class MPU6050:
    """
    Driver for the MPU6050 6-axis IMU (accelerometer + gyroscope).

    Args:
        i2c       : machine.I2C instance
        addr      : I2C address (default 0x68)
        accel_range: 0=±2g, 1=±4g, 2=±8g, 3=±16g
        gyro_range : 0=±250°/s, 1=±500°/s, 2=±1000°/s, 3=±2000°/s
    """

    def __init__(self, i2c: I2C, addr: int = MPU6050_ADDR,
                 accel_range: int = 0, gyro_range: int = 0):
        self.i2c = i2c
        self.addr = addr
        self._accel_range = accel_range
        self._gyro_range = gyro_range

        self._verify_device()
        self._init_device()

    # ------------------------------------------------------------------ #
    #  Private helpers                                                     #
    # ------------------------------------------------------------------ #

    def _read_byte(self, reg: int) -> int:
        return self.i2c.readfrom_mem(self.addr, reg, 1)[0]

    def _write_byte(self, reg: int, value: int) -> None:
        self.i2c.writeto_mem(self.addr, reg, bytes([value]))

    def _read_word(self, reg: int) -> int:
        """Read two bytes and combine into a signed 16-bit integer."""
        high = self.i2c.readfrom_mem(self.addr, reg, 1)[0]
        low  = self.i2c.readfrom_mem(self.addr, reg + 1, 1)[0]
        value = (high << 8) | low
        # Convert to signed
        if value >= 0x8000:
            value -= 0x10000
        return value

    def _verify_device(self) -> None:
        who = self._read_byte(WHO_AM_I)
        if who not in [0x68, 0x70, 0x71]:
            raise OSError(
                f"MPU6050/6500 not found at 0x{self.addr:02X} "
                f"(WHO_AM_I returned 0x{who:02X})"
            )

    def _init_device(self) -> None:
        # Wake up the device (clear sleep bit)
        self._write_byte(PWR_MGMT_1, 0x00)
        time.sleep_ms(100)

        # Sample rate divider — 1 kHz / (1 + 7) = 125 Hz
        self._write_byte(SMPLRT_DIV, 0x07)

        # Low-pass filter config (bandwidth ~44 Hz)
        self._write_byte(CONFIG, 0x03)

        # Gyroscope full-scale range
        self._write_byte(GYRO_CONFIG, self._gyro_range << 3)

        # Accelerometer full-scale range
        self._write_byte(ACCEL_CONFIG, self._accel_range << 3)

        # Enable data-ready interrupt
        self._write_byte(INT_ENABLE, 0x01)

    # ------------------------------------------------------------------ #
    #  Public API                                                          #
    # ------------------------------------------------------------------ #

    def get_raw_accel(self) -> tuple:
        """Return raw (ax, ay, az) 16-bit integers."""
        return (
            self._read_word(ACCEL_XOUT_H),
            self._read_word(ACCEL_YOUT_H),
            self._read_word(ACCEL_ZOUT_H),
        )

    def get_raw_gyro(self) -> tuple:
        """Return raw (gx, gy, gz) 16-bit integers."""
        return (
            self._read_word(GYRO_XOUT_H),
            self._read_word(GYRO_YOUT_H),
            self._read_word(GYRO_ZOUT_H),
        )

    def get_accel_g(self) -> tuple:
        """Return acceleration in g (ax, ay, az)."""
        scale = ACCEL_SCALE[self._accel_range]
        ax, ay, az = self.get_raw_accel()
        return (ax / scale, ay / scale, az / scale)

    def get_gyro_dps(self) -> tuple:
        """Return angular velocity in degrees/second (gx, gy, gz)."""
        scale = GYRO_SCALE[self._gyro_range]
        gx, gy, gz = self.get_raw_gyro()
        return (gx / scale, gy / scale, gz / scale)

    def get_temp_celsius(self) -> float:
        """Return die temperature in °C."""
        raw = self._read_word(TEMP_OUT_H)
        return (raw / 340.0) + 36.53

    def get_all(self) -> dict:
        """
        Return a dict with all sensor readings:
            accel_g   : (ax, ay, az) in g
            gyro_dps  : (gx, gy, gz) in °/s
            temp_c    : temperature in °C
        """
        return {
            "accel_g":  self.get_accel_g(),
            "gyro_dps": self.get_gyro_dps(),
            "temp_c":   self.get_temp_celsius(),
        }

    def calibrate(self, samples: int = 200) -> dict:
        """
        Calculate gyroscope offsets by averaging readings at rest.
        Place the sensor flat and still before calling this.

        Returns dict with 'gyro_offset' (gx, gy, gz) in °/s.
        """
        print(f"Calibrating gyroscope with {samples} samples...")
        gx_sum = gy_sum = gz_sum = 0.0
        for _ in range(samples):
            gx, gy, gz = self.get_gyro_dps()
            gx_sum += gx
            gy_sum += gy
            gz_sum += gz
            time.sleep_ms(5)
        offsets = (gx_sum / samples, gy_sum / samples, gz_sum / samples)
        print(f"Gyro offsets (°/s): {offsets}")
        return {"gyro_offset": offsets}