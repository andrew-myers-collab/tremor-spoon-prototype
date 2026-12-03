# IMU register constants. Set every value from the data sheet of your 6-axis IMU.
# The firmware keeps both servos centered while any value is None.

IMU_ADDR = None          # 7-bit I2C address
INIT_WRITES = None       # list of (register, value) pairs that wake the IMU and set 200 Hz output
REG_ACCEL = None         # first of 6 bytes: accel X, Y, Z (16-bit signed each)
REG_GYRO = None          # first of 6 bytes: gyro X, Y, Z (16-bit signed each)
ACCEL_LSB_PER_G = None   # counts per g at the chosen accel range
GYRO_LSB_PER_DPS = None  # counts per deg/s at the chosen gyro range
BIG_ENDIAN = None        # True if the high byte comes first


def configured():
    return None not in (IMU_ADDR, INIT_WRITES, REG_ACCEL, REG_GYRO,
                        ACCEL_LSB_PER_G, GYRO_LSB_PER_DPS, BIG_ENDIAN)


def to_int16(hi, lo):
    v = (hi << 8) | lo
    return v - 65536 if v > 32767 else v


def unpack3(buf):
    """Return three signed 16-bit values from 6 bytes."""
    out = []
    for k in range(0, 6, 2):
        a, b = buf[k], buf[k + 1]
        out.append(to_int16(a, b) if BIG_ENDIAN else to_int16(b, a))
    return out
