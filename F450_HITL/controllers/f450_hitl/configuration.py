import math

# Simulation timing

STEP_MS = 4
STEP_US = 4000

# Aircraft parameters

MASS_KG = 1.50
GRAVITY = 9.81

WHEELBASE_M = 0.450

ARM_OFFSET_M = WHEELBASE_M / (
    2.0 * math.sqrt(2.0)
)

# Proposed initial motor model.
# Replace with measured propulsion data later.

MAX_THRUST_N = 8.0
MOTOR_TIME_CONSTANT_S = 0.040
REACTION_TORQUE_RATIO_M = 0.015

# Protocol

PROTOCOL_VERSION = 1

SENSOR_MAGIC = 0x5348
MOTOR_MAGIC = 0x4D48

REQUIRED_VALIDITY = 0x1F

FLAG_ARMED = 0x01
FLAG_FAULT = 0x02
FLAG_VALID = 0x04

MOTOR_STOP_US = 1000
MOTOR_MAX_US = 2000

# Sensor conversion

GYRO_COUNTS_PER_DPS = 32768.0 / 2000.0
ACCEL_COUNTS_PER_G = 2048.0

TEMPERATURE_C = 25.0
SEA_LEVEL_PRESSURE_PA = 101325.0

# Virtual magnetic field in world coordinates.
# Webots world uses X forward, Y left, Z up
# for the aircraft's initial heading.

MAGNETIC_FIELD = (
    250.0,
    0.0,
    -400.0,
)

# Receiver order:
# Roll, pitch, throttle, yaw, ARM, ANGLE

SAFE_RC = (
    1500,
    1500,
    1000,
    1500,
    1000,
    1000,
)
