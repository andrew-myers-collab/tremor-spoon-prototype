# CircuitPython 9 or later. Two-axis tremor-cancel spoon prototype for bench tests only.
# Copy to the CIRCUITPY drive: this file, imu.py, and tremorsim/ with __init__.py,
# config.py, biquad.py, attitude.py, wflc.py, predict.py.
import time

import analogio
import board
import busio
import digitalio
import pwmio

import imu
from tremorsim import config as C
from tremorsim.attitude import Complementary, accel_pitch_deg, accel_roll_deg
from tremorsim.biquad import Chain, bandpass_sections, chain_response
from tremorsim.predict import Canceller
from tremorsim.wflc import WFLC

PIN_PITCH = board.D5
PIN_ROLL = board.D6
PIN_BUTTON = board.D9
PIN_VBAT = board.A2
VBAT_DIVIDER = 3.0      # battery voltage / pin voltage for the resistor divider
VBAT_LOW = 6.0          # 2-cell pack: center the servos under this voltage
SOFT_LIMIT = 30.0       # deg, software limit inside the +/- 45 deg servo travel
PERIOD_NS = 5000000     # 200 Hz loop


def servo_duty(deg):
    """1500 us center; 1000 to 2000 us = -45 to +45 deg; 20 ms frame at 50 Hz."""
    deg = max(-SOFT_LIMIT, min(SOFT_LIMIT, deg))
    us = 1500 + deg * 500 / 45
    return int(us * 65535 / 20000)


def make_canceller():
    sec = bandpass_sections(C.FS, C.BP_LO, C.BP_HI, C.BP_Q)
    return Canceller(C, Complementary(C.ALPHA, C.FS), Chain(sec),
                     WFLC(C.FS, C.MU0, C.MU1, C.F_INIT, C.BP_LO, C.BP_HI,
                          C.P_REF, C.P_ALPHA, C.P_FLOOR),
                     lambda f: chain_response(sec, f, C.FS))


def read_imu(i2c, buf):
    """Return (ax, ay, az) in g and (gx, gy, gz) in deg/s."""
    while not i2c.try_lock():
        pass
    try:
        i2c.writeto_then_readfrom(imu.IMU_ADDR, bytes([imu.REG_ACCEL]), buf)
        acc = [v / imu.ACCEL_LSB_PER_G for v in imu.unpack3(buf)]
        i2c.writeto_then_readfrom(imu.IMU_ADDR, bytes([imu.REG_GYRO]), buf)
        gyr = [v / imu.GYRO_LSB_PER_DPS for v in imu.unpack3(buf)]
    finally:
        i2c.unlock()
    return acc, gyr


def init_imu(i2c):
    while not i2c.try_lock():
        pass
    try:
        for reg, val in imu.INIT_WRITES:
            i2c.writeto(imu.IMU_ADDR, bytes([reg, val]))
    finally:
        i2c.unlock()


def main():
    pitch_pwm = pwmio.PWMOut(PIN_PITCH, frequency=50, duty_cycle=servo_duty(0))
    roll_pwm = pwmio.PWMOut(PIN_ROLL, frequency=50, duty_cycle=servo_duty(0))
    if not imu.configured():
        print("CONFIG: set IMU constants from the data sheet")
        while True:
            time.sleep(1)  # servos stay centered
    button = digitalio.DigitalInOut(PIN_BUTTON)
    button.switch_to_input(pull=digitalio.Pull.UP)
    vbat = analogio.AnalogIn(PIN_VBAT)
    i2c = busio.I2C(board.SCL, board.SDA, frequency=400000)
    init_imu(i2c)
    pitch, roll = make_canceller(), make_canceller()
    buf = bytearray(6)
    mode = "cancel"
    last_button = True
    tick = 0
    cmd_p = cmd_r = 0.0
    next_ns = time.monotonic_ns()
    while True:
        (ax, ay, az), (gx, gy, gz) = read_imu(i2c, buf)
        cmd_p = pitch.step(gy, accel_pitch_deg(ax, ay, az))
        cmd_r = roll.step(gx, accel_roll_deg(ay, az))
        pressed = not button.value
        if pressed and last_button:
            mode = "off" if mode == "cancel" else "cancel"
            pitch.mode = roll.mode = mode
            print("MODE", mode)
        last_button = not pressed
        volts = vbat.value * 3.3 / 65535 * VBAT_DIVIDER
        if volts < VBAT_LOW:
            cmd_p = cmd_r = 0.0  # low battery: center the servos
        tick += 1
        if tick % (C.FS // C.SERVO_HZ) == 0:  # 50 Hz servo update
            pitch_pwm.duty_cycle = servo_duty(cmd_p)
            roll_pwm.duty_cycle = servo_duty(cmd_r)
        next_ns += PERIOD_NS
        late = time.monotonic_ns() - next_ns
        if late > 0:
            print("OVERRUN", late // 1000, "us")
            next_ns = time.monotonic_ns()
        else:
            while time.monotonic_ns() < next_ns:
                pass


main()
