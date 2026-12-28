# GZ-05 model indicator verification

Completes the passive expiry check outstanding at 6b1f95a34b3bab0e2635898dea8450f5a5e8a3d8. The [offline contract](interface/contract.md) describes the earlier replay only. Its 320 exchanges and 23 faults are separate evidence. The previous script, fixture and report hashes were rechecked unchanged.

Jetty 10.8.0 headless, GZ01-Noble, non-root gzsim in a network namespace containing only loopback. The isolated test world embeds the GZ-04 F450 as static and attaches the stock PythonSystemLoader with a local indicator system. No original SDF changes. Model validity, name and static flag checked at configure. Same model entity and server process checked throughout. Indicator is private state of the Gazebo model system, with no force, motor, pose, device or controller output.

The system owns its own Sink from interface/replay.py. It checks host monotonic time on pre_update before reading a private Unix datagram. Each start opens one reference step 1 request. The manifest and scenario identify the replay inputs. Separate hashes below identify this test world. A one-shot sender wrote the A response and exited 113.571 ms before the deadline. No stop message was sent. The system cleared the 0.25 sentinel at 150.032340 ms from request and independently reported zero. B uses an explicit disconnect event. C tests a duplicate. These are local fixture messages. No live sensor loop or hard timing guarantee. A stalled simulator cannot update until its next callback.

| Event | Iteration | Indicator | Cause |
|---|---:|---:|---|
| configured | 0 | 0 | startup |
| paused | 0 | 0 | paused |
| start A | 102 | 0 | — |
| bridge reply | 135 | 0.25 | — |
| silent expiry | 252 | 0 | expired |
| latched | 433 | 0 | expired |
| old reply | 434 | 0 | expired |
| reused A | 435 | 0 | invalid restart |
| fresh B | 436 | 0 | — |
| accepted B | 437 | 0.25 | — |
| explicit disconnect | 438 | 0 | disconnect |
| late B | 439 | 0 | disconnect |
| fresh C | 440 | 0 | — |
| accepted C | 441 | 0.25 | — |
| duplicate C | 442 | 0 | unsolicited |

Local SHA-256 evidence

- model_test.py `3f21af2720d3f125ed672b4d9c20ae97fa2fd029ad998ad24ef003eff6af8ef1`
- replay.py `54ca7ee2c9f3f5d3b4c147cb24a4f4d8977a413f23c8caf565a134097464bf15`
- gz05_indicator.py `ab6170a09d6dd186ea358c2f8c5c7157fa4cfb278e357731a4080815347c88a5`
- indicator.sdf `6c426860817c44f11c138af5c49573714dcda18097dfcd4995c987b9990c4675`
- evidence/GZ-05/model/trace.json `7e1d9ded0dca68c3362c5340e97a21b20cf40d7b5603fc2219c73c0bb2af16b2`

From the simulator workspace in PowerShell, rerun replaces the model trace and generated indicator.sdf. Timing and process IDs vary.

~~~powershell
wsl.exe -d GZ01-Noble --exec unshare -n -- sh -ec 'ip link set lo up; exec runuser -u gzsim -- env -i HOME=/home/gzsim PATH=/usr/bin:/bin GZ_IP=127.0.0.1 GZ_PARTITION=gz05 PYTHONDONTWRITEBYTECODE=1 PYTHONPATH="$PWD/interface" python3 -B interface/model_test.py'
~~~
