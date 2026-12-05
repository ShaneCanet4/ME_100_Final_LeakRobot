"""Basic MicroPython I2C driver for the ST LSM6DSO/LSM6DSOX IMU.

Provides ``accel()`` in g and ``gyro()`` in degrees/second. Based on the
MicroPython LSM6DSOX driver by Damien P. George and Ibrahim Abdelkader,
distributed under the MIT license.
"""

from micropython import const
import time

_WHO_AM_I = const(0x0F)
_CTRL1_XL = const(0x10)
_CTRL2_G = const(0x11)
_CTRL3_C = const(0x12)
_OUTX_L_G = const(0x22)
_OUTX_L_XL = const(0x28)
_DEVICE_ID = const(0x6C)
_DEFAULT_ADDR = const(0x6A)


class LSM6DSOX:
    """Read accelerometer and gyroscope samples over an I2C bus."""

    def __init__(self, bus, cs=None, address=_DEFAULT_ADDR, gyro_odr=104,
                 accel_odr=104, gyro_scale=1000, accel_scale=4, ucf=None):
        if cs is not None or ucf is not None:
            raise ValueError("this project driver supports basic I2C reads only")
        if gyro_scale not in (250, 500, 1000, 2000):
            raise ValueError("gyro_scale must be 250, 500, 1000, or 2000")
        if accel_scale not in (2, 4, 8, 16):
            raise ValueError("accel_scale must be 2, 4, 8, or 16")
        if gyro_odr != accel_odr:
            raise ValueError("gyro and accelerometer ODR must match")
        if gyro_odr not in (12, 26, 52, 104, 208, 416, 888):
            raise ValueError("unsupported output data rate")
        self.bus = bus
        self.address = address
        self.gyro_scale = 32768.0 / gyro_scale
        self.accel_scale = 32768.0 / accel_scale
        self._buffer = bytearray(6)

        if self._read_reg(_WHO_AM_I) != _DEVICE_ID:
            raise OSError("LSM6DSO WHO_AM_I mismatch at 0x%02X" % address)

        # Soft reset, then wait for the device to clear its reset bit.
        self._write_reg(_CTRL3_C, 0x01)
        for _ in range(20):
            if not self._read_reg(_CTRL3_C) & 0x01:
                break
            time.sleep_ms(5)
        else:
            raise OSError("LSM6DSO soft reset timed out")

        gyro_odr_bits = {
            12: 0x10, 26: 0x20, 52: 0x30, 104: 0x40,
            208: 0x50, 416: 0x60, 888: 0x70,
        }[gyro_odr]
        gyro_fs_bits = {250: 0x00, 500: 0x04,
                        1000: 0x08, 2000: 0x0C}[gyro_scale]
        accel_fs_bits = {2: 0x00, 4: 0x08,
                         8: 0x0C, 16: 0x04}[accel_scale]

        # Block-data-update and register auto-increment; enable both sensors.
        self._write_reg(_CTRL3_C, 0x44)
        self._write_reg(_CTRL1_XL, gyro_odr_bits | accel_fs_bits | 0x02)
        self._write_reg(_CTRL2_G, gyro_odr_bits | gyro_fs_bits)

    def _read_reg(self, register):
        return self.bus.readfrom_mem(self.address, register, 1)[0]

    def _write_reg(self, register, value):
        self.bus.writeto_mem(self.address, register, bytes((value,)))

    def _read_axis(self, low, high):
        value = self._buffer[low] | (self._buffer[high] << 8)
        return value - 65536 if value & 0x8000 else value

    def gyro(self):
        """Return (x, y, z) angular rate in degrees per second."""
        self.bus.readfrom_mem_into(self.address, _OUTX_L_G, self._buffer)
        scale = self.gyro_scale
        return (self._read_axis(0, 1) / scale,
                self._read_axis(2, 3) / scale,
                self._read_axis(4, 5) / scale)

    def accel(self):
        """Return (x, y, z) specific force in g, including gravity."""
        self.bus.readfrom_mem_into(self.address, _OUTX_L_XL, self._buffer)
        scale = self.accel_scale
        return (self._read_axis(0, 1) / scale,
                self._read_axis(2, 3) / scale,
                self._read_axis(4, 5) / scale)
