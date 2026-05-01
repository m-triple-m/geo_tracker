"""
MicroPython - ESP32 MPU6050 via I2C on UART2 Pins
===================================================
MPU6050 is an I2C device. We use GPIO16 (RX2) and GPIO17 (TX2)
as SDA and SCL for software I2C.

Wiring:
  MPU6050 VCC  → ESP32 3.3V
  MPU6050 GND  → ESP32 GND
  MPU6050 SDA  → ESP32 GPIO16 (RX2)
  MPU6050 SCL  → ESP32 GPIO17 (TX2)
  MPU6050 AD0  → GND  (I2C address = 0x68)

Author: Generated for ESP32 MicroPython
"""

from machine import Pin, SoftI2C
import time
import struct

# ── I2C Setup ────────────────────────────────────────────────────────────────
# GPIO16 = RX2 → SDA
# GPIO17 = TX2 → SCL
i2c = SoftI2C(scl=Pin(17), sda=Pin(16), freq=400_000)

# ── MPU6050 Constants ─────────────────────────────────────────────────────────
MPU_ADDR      = 0x68   # AD0 pin LOW  (use 0x69 if AD0 is HIGH)

# Register addresses
PWR_MGMT_1    = 0x6B
ACCEL_CONFIG  = 0x1C
GYRO_CONFIG   = 0x1B
ACCEL_XOUT_H  = 0x3B
GYRO_XOUT_H   = 0x43
TEMP_OUT_H    = 0x41

# Full-scale range settings
ACCEL_FS_2G   = 0x00   # ±2g  → 16384 LSB/g
ACCEL_FS_4G   = 0x08   # ±4g  → 8192  LSB/g
ACCEL_FS_8G   = 0x10   # ±8g  → 4096  LSB/g
ACCEL_FS_16G  = 0x18   # ±16g → 2048  LSB/g

GYRO_FS_250   = 0x00   # ±250 °/s  → 131   LSB/°/s
GYRO_FS_500   = 0x08   # ±500 °/s  → 65.5  LSB/°/s
GYRO_FS_1000  = 0x10   # ±1000°/s  → 32.8  LSB/°/s
GYRO_FS_2000  = 0x18   # ±2000°/s  → 16.4  LSB/°/s

# Sensitivity divisors (must match config below)
ACCEL_SENSITIVITY = 16384.0   # LSB/g   for ±2g
GYRO_SENSITIVITY  = 131.0     # LSB/°/s for ±250°/s


# ── Helper Functions ──────────────────────────────────────────────────────────
def write_reg(addr, reg, value):
    i2c.writeto_mem(addr, reg, bytes([value]))


def read_reg(addr, reg, length):
    return i2c.readfrom_mem(addr, reg, length)


def bytes_to_int16(high, low):
    """Combine two bytes into a signed 16-bit integer."""
    value = (high << 8) | low
    if value >= 0x8000:
        value -= 0x10000
    return value


# ── Initialise MPU6050 ────────────────────────────────────────────────────────
def mpu_init():
    # Scan bus and verify device is present
    devices = i2c.scan()
    if MPU_ADDR not in devices:
        raise OSError(
            f"MPU6050 not found at 0x{MPU_ADDR:02X}. "
            f"Detected devices: {[hex(d) for d in devices]}"
        )
    print(f"MPU6050 found at 0x{MPU_ADDR:02X}")

    # Wake up – clear sleep bit
    write_reg(MPU_ADDR, PWR_MGMT_1, 0x00)
    time.sleep_ms(100)

    # Configure accelerometer: ±2g
    write_reg(MPU_ADDR, ACCEL_CONFIG, ACCEL_FS_2G)

    # Configure gyroscope: ±250 °/s
    write_reg(MPU_ADDR, GYRO_CONFIG, GYRO_FS_250)

    print("MPU6050 initialised successfully.")


# ── Read Raw Sensor Data ──────────────────────────────────────────────────────
def read_raw_data():
    """
    Read all 14 bytes starting at ACCEL_XOUT_H:
      Bytes 0-5  : Accel X, Y, Z (2 bytes each, big-endian signed)
      Bytes 6-7  : Temperature
      Bytes 8-13 : Gyro  X, Y, Z (2 bytes each, big-endian signed)
    """
    raw = read_reg(MPU_ADDR, ACCEL_XOUT_H, 14)

    ax_raw = bytes_to_int16(raw[0],  raw[1])
    ay_raw = bytes_to_int16(raw[2],  raw[3])
    az_raw = bytes_to_int16(raw[4],  raw[5])
    temp_raw = bytes_to_int16(raw[6], raw[7])
    gx_raw = bytes_to_int16(raw[8],  raw[9])
    gy_raw = bytes_to_int16(raw[10], raw[11])
    gz_raw = bytes_to_int16(raw[12], raw[13])

    return ax_raw, ay_raw, az_raw, temp_raw, gx_raw, gy_raw, gz_raw


# ── Convert to Physical Units ─────────────────────────────────────────────────
def read_sensor():
    """Return scaled acceleration (g), temperature (°C), gyroscope (°/s)."""
    ax_r, ay_r, az_r, t_r, gx_r, gy_r, gz_r = read_raw_data()

    ax = ax_r / ACCEL_SENSITIVITY
    ay = ay_r / ACCEL_SENSITIVITY
    az = az_r / ACCEL_SENSITIVITY

    temperature = (t_r / 340.0) + 36.53   # formula from datasheet

    gx = gx_r / GYRO_SENSITIVITY
    gy = gy_r / GYRO_SENSITIVITY
    gz = gz_r / GYRO_SENSITIVITY

    return ax, ay, az, temperature, gx, gy, gz


# ── Main Loop ─────────────────────────────────────────────────────────────────
def main():
    mpu_init()

    print("\n{:<6} {:>8} {:>8} {:>8}  {:>8} {:>8} {:>8}  {:>8}".format(
        "Count", "Ax(g)", "Ay(g)", "Az(g)",
        "Gx(°/s)", "Gy(°/s)", "Gz(°/s)", "Temp(°C)"
    ))
    print("-" * 75)

    count = 0
    while True:
        try:
            ax, ay, az, temp, gx, gy, gz = read_sensor()

            print("{:<6} {:>8.3f} {:>8.3f} {:>8.3f}  {:>8.2f} {:>8.2f} {:>8.2f}  {:>8.2f}".format(
                count, ax, ay, az, gx, gy, gz, temp
            ))
            count += 1
            time.sleep_ms(200)   # 5 Hz – adjust as needed

        except OSError as e:
            print("I2C read error:", e)
            time.sleep_ms(500)


# ── Entry Point ───────────────────────────────────────────────────────────────
if __name__ == "__main__":
    main()