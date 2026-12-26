from configuration import SAFE_RC


class FlightControls:
    def __init__(self):
        self.arm_requested = False
        self.angle_requested = True

        self.throttle = 1000
        self.previous_keys = set()

        self.armed_confirmed = False
        self.was_armed = False

        self.inhibit = False

    def stop(self):
        self.arm_requested = False
        self.throttle = 1000
        self.armed_confirmed = False
        self.was_armed = False
        self.inhibit = True

    def feedback(self, armed):
        if armed and not self.arm_requested:
            self.stop()
            raise RuntimeError(
                "Unexpected armed feedback"
            )

        if self.was_armed and not armed:
            self.stop()
            return

        self.armed_confirmed = armed
        self.was_armed = armed

    def update(self, keys, sequence):
        pressed = keys - self.previous_keys
        self.previous_keys = set(keys)

        if 32 in keys:
            self.stop()
            return list(SAFE_RC)

        if self.inhibit:
            if not keys:
                self.inhibit = False

            return list(SAFE_RC)

        if ord("D") in keys:
            self.stop()
            return list(SAFE_RC)

        if sequence < 250:
            return list(SAFE_RC)

        if (
            ord("M") in pressed
            and not self.arm_requested
        ):
            self.angle_requested = (
                not self.angle_requested
            )

        if (
            ord("A") in pressed
            and self.throttle == 1000
        ):
            self.arm_requested = True

        if not self.arm_requested:
            self.throttle = 1000

        elif self.armed_confirmed:
            if ord("W") in keys:
                self.throttle += 1

            if ord("S") in keys:
                self.throttle -= 1

            self.throttle = min(
                2000,
                max(1000, self.throttle),
            )

        rc = list(SAFE_RC)

        rc[2] = self.throttle
        rc[4] = 2000 if self.arm_requested else 1000
        rc[5] = 2000 if self.angle_requested else 1000

        if self.armed_confirmed:
            if ord("J") in keys:
                rc[0] = 1450

            elif ord("L") in keys:
                rc[0] = 1550

            if ord("I") in keys:
                rc[1] = 1450

            elif ord("K") in keys:
                rc[1] = 1550

            if ord("Q") in keys:
                rc[3] = 1450

            elif ord("E") in keys:
                rc[3] = 1550

        return rc
