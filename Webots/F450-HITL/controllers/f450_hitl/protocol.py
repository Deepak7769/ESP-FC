import struct

SENSOR_FRAME = struct.Struct("<HBBII3h3h3hIh6HH")
MOTOR_FRAME = struct.Struct("<HBBII4HH")

assert SENSOR_FRAME.size == 50
assert MOTOR_FRAME.size == 22
