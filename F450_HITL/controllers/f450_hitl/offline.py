"""Presentation and offline fixtures only. No controller or serial imports."""
from pid_profile import DEFAULTS, editable, validate
from protocol import decode_sensor

STALE_SECONDS = 0.75


def snapshot(mode, packet, reply_us, received):
    frame = decode_sensor(packet)
    return dict(mode=mode, sequence=frame[3], sim_us=frame[4],
                mask=frame[2], gyro=frame[5:8], accel=frame[8:11],
                mag=frame[11:14], pressure=frame[14], temp=frame[15],
                reply_us=reply_us, received=received)


def describe(data, now):
    if "error" in data:
        return "FAULT | " + data["error"], "No valid current sample"
    if "received" not in data:
        return data.get("status", "Waiting for controller"), "No valid sample yet"
    mock = data["mode"] == "virtual"
    age = max(0, now - data["received"])
    stale = age >= STALE_SECONDS
    if mock:
        link = "Disconnected | mock throttle only | no aircraft PID"
    else:
        link = ("Serial reply stale" if stale else "Validated serial reply")
        link += " | firmware gains unknown (no readback)"
    validity = "STALE" if stale else "Packet valid"
    detail = (
        f"{validity}   •   mask 0x{data['mask']:02X}   •   age {age:.2f} s\n"
        f"Frame {data['sequence']}   •   simulation {data['sim_us']} µs\n"
        f"{'Mock' if mock else 'Controller'} timestamp {data['reply_us']} µs\n\n"
        f"Gyro XYZ (counts)       {tuple(data['gyro'])}\n"
        f"Accel XYZ (counts)      {tuple(data['accel'])}\n"
        f"Magnetic XYZ (counts)   {tuple(data['mag'])}\n"
        f"Pressure                {data['pressure']} Pa\n"
        f"Temperature             {data['temp'] / 100:.2f} °C"
    )
    return link, detail


def profile(rows):
    rows = validate(rows)
    return tuple(tuple(value if editable(g, t) else DEFAULTS[g][t]
                       for t, value in enumerate(row))
                 for g, row in enumerate(rows))


def replay(rows):
    """Unitless classroom example, three fixed samples, no motor path."""
    result = []
    for p, i, d in profile(rows):
        total = previous = 0
        samples = []
        for error in (1, 1, 0):
            total += error
            samples.append(p * error + i * total + d * (error - previous))
            previous = error
        result.append(tuple(samples))
    return result
