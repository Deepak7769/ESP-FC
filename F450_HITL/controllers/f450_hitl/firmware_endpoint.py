import os

from pathlib import Path

import time

from collections import deque

from configuration import STEP_US

from protocol import (
    MOTOR,
    ProtocolError,
    decode_motor,
    decode_sensor,
)


BAUD_RATE = 921600

STEP_NS = STEP_US * 1000

RESPONSE_TIMEOUT_NS = 10_000_000
MAX_SEND_INTERVAL_NS = 11_000_000

MAX_HISTORY = 2500


class FirmwareEndpoint:
    def __init__(self, stream, clock=None, sleep=None):
        self.stream = stream

        self.clock = clock or time.perf_counter_ns
        self.sleep = sleep or time.sleep

        self.sequence = 0
        self.simulation_time = 0

        self.last_send = None
        self.last_controller_time = None

        self.faulted = False
        self.closed = False

        self.frames = 0
        self.fault_reason = ""

        self.round_trips = deque(maxlen=MAX_HISTORY)
        self.send_intervals = deque(maxlen=MAX_HISTORY)
        self.controller_intervals = deque(
            maxlen=MAX_HISTORY
        )

    @classmethod
    def open(cls, port):
        import serial

        if not port:
            raise ValueError("Explicit serial port required")

        stream = serial.Serial(
            port=None,
            baudrate=BAUD_RATE,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=0,
            write_timeout=0.005,
            rtscts=False,
            dsrdtr=False,
            xonxoff=False,
        )

        stream.port = port
        stream.dtr = True
        stream.rts = False

        try:
            stream.open()

            # Allow initial USB/UART startup before frame zero.
            time.sleep(2.0)

            stream.reset_input_buffer()

            profile_path = os.environ.get(
                "F450_PID_PROFILE",
                "",
            ).strip()

            if profile_path:
                from pid_profile import (
                    configure,
                    load_profile,
                    save_profile,
                )

                requested = load_profile(
                    profile_path
                )

                original, readback = configure(
                    stream,
                    requested,
                )

                result_path = os.environ.get(
                    "F450_PID_READBACK",
                    "",
                ).strip()

                if result_path:
                    save_profile(
                        Path(result_path),
                        readback,
                    )

                print(
                    "Simulation PID readback verified"
                )

                print(
                    f"Previous gains: {original}"
                )

                print(
                    f"Applied gains: {readback}"
                )

            return cls(stream)

        except Exception:
            stream.close()
            raise

    def _pace(self):
        if self.last_send is None:
            return

        target = self.last_send + STEP_NS

        while True:
            now = self.clock()
            remaining = target - now

            if remaining <= 0:
                break

            if remaining > 1_000_000:
                self.sleep(
                    (remaining - 500_000)
                    / 1_000_000_000
                )

        interval = self.clock() - self.last_send

        if interval >= MAX_SEND_INTERVAL_NS:
            raise ProtocolError(
                "Host scheduling deadline exceeded"
            )

    def _read_response(self, deadline):
        result = bytearray()

        while len(result) < MOTOR.size:
            if self.clock() >= deadline:
                raise ProtocolError(
                    "Motor response timeout"
                )

            data = self.stream.read(
                MOTOR.size - len(result)
            )

            if data:
                result.extend(data)

        if self.clock() >= deadline:
            raise ProtocolError(
                "Late motor response"
            )

        return bytes(result)

    def exchange(self, packet):
        if self.closed:
            raise ProtocolError("Endpoint closed")

        if self.faulted:
            raise ProtocolError("Endpoint fault latched")

        try:
            values = decode_sensor(packet)

            if values[3] != self.sequence:
                raise ProtocolError(
                    "Unexpected sensor sequence"
                )

            if values[4] != self.simulation_time:
                raise ProtocolError(
                    "Unexpected simulation time"
                )

            if self.frames == 0:
                if values[20] >= 1700:
                    raise ProtocolError(
                        "Initial ARM must be low"
                    )

                if values[18] > 1050:
                    raise ProtocolError(
                        "Initial throttle must be low"
                    )

            self._pace()

            if self.stream.in_waiting:
                raise ProtocolError(
                    "Unexpected queued serial data"
                )

            start = self.clock()

            if self.last_send is not None:
                interval = start - self.last_send

                if interval >= MAX_SEND_INTERVAL_NS:
                    raise ProtocolError(
                        "Late sensor transmission"
                    )

                self.send_intervals.append(
                    interval / 1000.0
                )

            self.last_send = start

            written = self.stream.write(packet)

            if written != len(packet):
                raise ProtocolError(
                    "Incomplete sensor transmission"
                )

            response = self._read_response(
                start + RESPONSE_TIMEOUT_NS
            )

            armed, motors, controller_time = (
                decode_motor(
                    response,
                    self.sequence,
                )
            )

            if values[20] < 1700 and armed:
                raise ProtocolError(
                    "Armed response while ARM is low"
                )

            end = self.clock()

            self.round_trips.append(
                (end - start) / 1000.0
            )

            if self.last_controller_time is not None:
                delta = (
                    controller_time
                    - self.last_controller_time
                ) & 0xFFFFFFFF

                self.controller_intervals.append(
                    delta
                )

            self.last_controller_time = controller_time

            self.sequence = (
                self.sequence + 1
            ) & 0xFFFFFFFF

            self.simulation_time = (
                self.simulation_time + STEP_US
            ) & 0xFFFFFFFF

            self.frames += 1

            return response

        except Exception as error:
            self.faulted = True
            self.fault_reason = str(error)
            raise

    @staticmethod
    def _stats(values):
        if not values:
            return None

        ordered = sorted(values)

        index = int(
            0.99 * (len(ordered) - 1)
        )

        return {
            "samples": len(ordered),
            "minimum_us": round(ordered[0], 1),
            "average_us": round(
                sum(ordered) / len(ordered),
                1,
            ),
            "p99_us": round(ordered[index], 1),
            "maximum_us": round(ordered[-1], 1),
        }

    def statistics(self):
        return {
            "frames": self.frames,
            "faulted": self.faulted,
            "fault_reason": self.fault_reason,
            "round_trip": self._stats(
                self.round_trips
            ),
            "host_send_interval": self._stats(
                self.send_intervals
            ),
            "controller_output_interval": self._stats(
                self.controller_intervals
            ),
        }

    def close(self):
        if self.closed:
            return

        self.closed = True
        self.stream.close()
