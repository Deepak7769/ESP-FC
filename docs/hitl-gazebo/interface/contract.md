# GZ-05 offline mock contract v1

Run from the HITL Simulation root with `wsl.exe -d GZ01-Noble -- python3 -B interface/replay.py`. Uses Python standard library, local files and one anonymous process pipe. No Gazebo launch, networking, device, firmware, force or motor path. Creates fixtures/session.jsonl if absent, otherwise requires byte equality. Replaces evidence/GZ-05/results.json on rerun. Elapsed time and report hash will vary.

## Replay

640 LF-terminated UTF-8 lines alternate observation and mock reply. Each line is exactly Python json.dumps with sorted keys, separators (comma, colon), default ASCII escaping and allow_nan=False. Envelope keys body and crc32. CRC is unsigned zlib.crc32 over canonical body bytes for accidental corruption only. Maximum 2048 characters. Reject any deviation including duplicate keys. Trusted local fixture only.

Body fields shared by both directions

- v integer 1, session nonempty local identifier (fixture for replay), step integer 1–320, sim_ns integer step × 10000000, valid true. Step counts observations every ten physics steps. Omit the initial 1 ms sample.
- manifest is SHA-256 of evidence/GZ-03/manifest.json, identical to config/f450.json. This is the empty-world base. scenario is GZ-04 scenario_sha256 over the sorted JSON path-to-hash map using Python default separators. It binds the base, actual passive world, model and capture script. Verify pinned GZ-04 reference bytes and recompute both digests before replay. Echo both hex strings exactly.
- kind observation carries payload [ax,ay,az,gx,gy,gz,qw,qx,qy,qz,height,vz]. Body FLU specific force in m/s² and angular rate in rad/s, recorded orientation wxyz, relative height in m and vertical velocity in m/s, world ENU. Match simultaneous GZ-04 records exactly. No added noise or transform.
- kind mock carries a dimensionless finite numeric sentinel in [0,1], excluding booleans. Endpoint returns 0.25 to expose stale retention. No actuator mapping.

## Stop and recovery

Start paused at zero. Only explicit start opens an unused ID within one sink lifetime. One pending request, one exact echo. Each accepted value expires 150 ms from request issuance under GZ-02 policy. A pending request cannot extend the previous lease. At or after expiry reject even matching input. Invalid reply, duplicate, disconnect, pause, reset or expiry clears pending state and session and latches zero. Reject replay and reused ID. Fresh start remains zero until a new match. IDs are test constants, with no persistence across runs.

Fault tests inject logical nanoseconds, silence and direct stop events. The separate bridge process sends once and exits normally. The surviving Python sink polls host monotonic time at roughly 1 ms intervals. Scheduling can delay detection. No interactive timing guarantee. The sink models receiver expiry only. No watchdog runs inside Gazebo, no live transport or model pause was tested, and sink process failure is uncovered. Actual model-side expiry remains an open gate.
