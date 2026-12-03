"""Constants shared by the simulation and the firmware. Imports nothing."""

FS = 200            # controller rate, Hz
ALPHA = 0.98        # complementary filter weight on the gyro path
BP_LO = 3.0         # band-pass high-pass corner, Hz
BP_HI = 12.0        # band-pass low-pass corner, Hz
BP_Q = 0.7071       # Q of both band-pass sections
MU0 = 2e-5          # WFLC frequency step size at power P_REF (see README, rule 4)
MU1 = 0.01          # WFLC weight step size
P_REF = 12.5        # reference power of s, deg^2 (a 5 deg sine)
P_ALPHA = 0.005     # weight of the new sample in the running power of s
P_FLOOR = 0.05      # lower limit of the running power, deg^2
F_INIT = 8.0        # WFLC start frequency, Hz
SERVO_TAU = 0.020   # servo first-order lag, s
SERVO_DEAD = 0.005  # servo dead time, s
SERVO_RATE = 400    # servo rate limit, deg/s
SERVO_RANGE = 30    # servo range limit, deg
SERVO_QUANT = 0.5   # servo output step, deg
SERVO_HZ = 50       # servo command update rate, Hz
GAIN_CAP = 2.0      # maximum compensation gain

PLANT_HZ = 1000     # simulation plant integration rate, Hz
