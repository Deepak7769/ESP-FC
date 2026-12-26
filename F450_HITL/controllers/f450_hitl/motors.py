import math

from configuration import (
    ARM_OFFSET_M,
    MAX_THRUST_N,
    MOTOR_TIME_CONSTANT_S,
    REACTION_TORQUE_RATIO_M,
    STEP_MS,
)


D = ARM_OFFSET_M

# Webots body frame:
# +X forward
# +Y left
# +Z upward

POSITIONS = (
    (-D, -D, 0.0),  # M1 rear right
    ( D, -D, 0.0),  # M2 front right
    (-D,  D, 0.0),  # M3 rear left
    ( D,  D, 0.0),  # M4 front left
)

# Proposed body reaction-torque signs.
# Validate against firmware yaw response in SIM-11.

YAW_SIGNS = (
     1.0,
    -1.0,
    -1.0,
     1.0,
)


class VirtualMotors:
    def __init__(self, aircraft):
        self.aircraft = aircraft
        self.speed = [0.0] * 4

        dt = STEP_MS / 1000.0

        self.alpha = 1.0 - math.exp(
            -dt / MOTOR_TIME_CONSTANT_S
        )

    def stop(self):
        self.speed = [0.0] * 4

    def apply(self, armed, commands):
        if not armed:
            self.stop()
            return

        if len(commands) != 4:
            self.stop()
            raise ValueError("Invalid motor count")

        if not all(
            1000 <= command <= 2000
            for command in commands
        ):
            self.stop()
            raise ValueError("Invalid motor command")

        yaw_torque = 0.0

        for index, command in enumerate(commands):
            target = (command - 1000.0) / 1000.0

            self.speed[index] += self.alpha * (
                target - self.speed[index]
            )

            thrust = (
                MAX_THRUST_N
                * self.speed[index] ** 2
            )

            self.aircraft.addForceWithOffset(
                [0.0, 0.0, thrust],
                list(POSITIONS[index]),
                True,
            )

            yaw_torque += (
                YAW_SIGNS[index]
                * thrust
                * REACTION_TORQUE_RATIO_M
            )

        self.aircraft.addTorque(
            [0.0, 0.0, yaw_torque],
            True,
        )
