# Gazebo firmware integration readiness

Reviewed [a416493](https://github.com/Deepak7769/ESP-FC/blob/a41649334b787cf5191f96987bb07f3cd3efc470/docs/hitl-gazebo/MODULES.md) on `hitl-gazebo-modular`. Architecture review only. **Proceed with disconnected design. Closed-loop testing and hardware use remain blocked.** GZ-10 and GZ-11 passed within scope. GZ-12 has partial evidence only.

## What is missing

[GZ-09](https://github.com/Deepak7769/ESP-FC/blob/a41649334b787cf5191f96987bb07f3cd3efc470/docs/hitl-gazebo/MODULES.md) demonstrates an unpowered scene, separate offline replay and receive-only diagnostics tested with a mock. Selecting a COM port cannot feed observations to firmware or return its results to physics. Preserve this launcher unchanged as the passive baseline. No test credit transfers from Webots.

[PlatformIO](https://github.com/Deepak7769/ESP-FC/blob/a41649334b787cf5191f96987bb07f3cd3efc470/platformio.ini#L62-L205) lists no dedicated Gazebo target. The ESP32 profile names lolin32, which cannot identify the owner's board. [Startup](https://github.com/Deepak7769/ESP-FC/blob/a41649334b787cf5191f96987bb07f3cd3efc470/lib/Espfc/src/Espfc.cpp#L26-L37) initializes hardware and the mixer before sensor processing. [Mixer startup](https://github.com/Deepak7769/ESP-FC/blob/a41649334b787cf5191f96987bb07f3cd3efc470/lib/Espfc/src/Output/Mixer.cpp#L13-L66) binds physical drivers. Both [normal and safe output](https://github.com/Deepak7769/ESP-FC/blob/a41649334b787cf5191f96987bb07f3cd3efc470/lib/Espfc/src/Output/Mixer.cpp#L310-L357) write and apply values. Disarming, closing the host or sending minimum values cannot establish pin isolation.

## Recommended boundary

A distinct test build is feasible in principle. Start with a host executable using the actual ESP-FC processing code and test-only replacements for hardware and time. This tests shared firmware logic in software. Only a separately verified board build can demonstrate hardware-in-the-loop operation. A runtime switch in a production image would leave physical paths reachable.

Gazebo owns time and physics. A private local bridge passes simulated observations and scripted bench inputs to the test process. Only validated virtual mixer results may affect the simulated model. Keep truth for comparison, observers read-only and settings ephemeral. No production configuration writes, physical inputs, radio, device forwarding or physical output backends. Preserve firmware safety checks. If they prevent a test, record the block.

## GZ-10 acceptance

**PASS for the disconnected reference contract only.** [Implementation 1e4f719](https://github.com/Deepak7769/ESP-FC/commit/1e4f719ffc88b7f83f80162296ef86ede10367c3) adds the [contract](ARCHITECTURE.md#gz-10--disconnected-observation-contract-v1) and three host test files. GitHub connector readback matched all four submitted texts. The profile blob matched the digest in both records.

Connector-backed JavaScript validation ran the retrieved [check function](gz10/contract.cjs) in V8 against both retrieved fixtures. One complete capture passed and all 19 mutations failed as expected. Coverage includes units, frames, duplicate rotor identity, version, source, session, digest, step, time, validity, duplicate and unknown fields, numeric overflow, swapped coordinates, truncation, repetition and reversal.

The connector exposed no direct Node runner. The Node file-loading wrapper and GitHub Actions were not exercised. No firmware, simulation or hardware tests ran. The passive launcher remains unchanged. No later gate is accepted.

## GZ-11 isolation acceptance

**PASS for the disconnected Linux x86-64 probe only.** [Tested revision ace3d34](https://github.com/Deepak7769/ESP-FC/commit/ace3d34dd0c158064133daec5cbc9037be63bd27) passed [GitHub Actions 52293012932](https://github.com/Deepak7769/ESP-FC/actions/runs/52293012932). [Evidence artifact 18049596216](https://github.com/Deepak7769/ESP-FC/actions/runs/52293012932/artifacts/18049596216) includes the link map, dependencies, symbols, disassembly and executable. Binary espfc-gz11-host-only-v1 SHA-256 `7b8f64c555f39cc5436b75599d8d12b2ced6ad0488ed47f8f68119dce8a698fa`.

The job rejected four mixed environment settings, an extra target, missing host identity and eleven incompatible defines. Direct static ld trace listed only probe.o. No undefined symbols, interpreter or dynamic section. The five code symbols were _start, check, FakeBench reset and requestOutput, and Espfc::Utils::deadband<int>. The sole syscall was exit (60). The probe returned zero. Earlier runs failed on freestanding math headers and a mnemonic scan matching C++ type names. Both checks were corrected before acceptance.

### Production paths excluded

Audit at [2daba0a](https://github.com/Deepak7769/ESP-FC/tree/2daba0a8dbeee7d96d79e34eadc1181afecbc689), paths relative to lib/Espfc/src unless noted.

- Repository src/main.cpp:42,128,159 enters Espfc.cpp:26–37, including LED, serial, hardware, mixer and buzzer initialization. Output/Mixer.cpp:13–66 binds motor and servo drivers.
- Espfc.cpp:153 updates the mixer. Invalid samples, disarm and gyro faults can still reach safe writes at 181,191,284–311. Output/Mixer.cpp:314–357 applies normal and safe values to both driver types.
- Connect/MspProcessor.cpp:1838–1850 changes disarmed values. The guarded passthrough path at 2023–2036 can schedule ESC processing. Connect/Cli.cpp:1692 and Connect/MspProcessor.cpp:2170 reach Hardware.cpp:206–214, which ends drivers and resets the board.
- None of these translation units or their startup hooks belong to the probe. Its only project header is Utils/Math.hpp. It exercises deadband with a synthetic tick and checks refusal before and during a synthetic fault and after memory reset. No output values, backend, transport or persistent settings exist.

This receipt applies only to the inspected binary and build recipe. It does not exercise production startup, recovery, sensor processing, control or mixer behavior. Any expanded link requires fresh isolation evidence. No simulator, board or physical I/O was tested. GZ-12 and later gates remain unaccepted.

## GZ-12 firmware replay

**PARTIAL. Component replay passed. Full gate remains blocked.** [Revision c76197f](https://github.com/Deepak7769/ESP-FC/commit/c76197fadd9609258ebc0bdd0ec2244434267bd3) passed [Actions job 161725953207](https://github.com/Deepak7769/ESP-FC/actions/runs/52294519860/job/161725953207). [Fresh link evidence](https://github.com/Deepak7769/ESP-FC/actions/runs/52294519860/artifacts/18049687620) for espfc-gz12-host-only-v1, SHA-256 `f0e87957c2c6823de12f224c04fa28693873a63fc5e3ee2077f1b85ba2470173`. Run 52294434541 stopped before execution on a shell quoting error. The passing revision compares complete code symbol signatures.

[Replay](../../tests/gz12/replay.cpp) embeds a separate synthetic scalar capture. GZ-10 has position only. Steps 0–3 at 0, 500, 1000, 2000 µs carry 2, 8, −4, 6 rad/s. Test micros() returns recorded time and Hal::abort traps. Actual [Timer::check](https://github.com/Deepak7769/ESP-FC/blob/c76197fadd9609258ebc0bdd0ec2244434267bd3/lib/Espfc/src/Utils/Timer.cpp) at 1000 µs skips step 1. The real [Sma](https://github.com/Deepak7769/ESP-FC/blob/c76197fadd9609258ebc0bdd0ec2244434267bd3/lib/Espfc/src/Utils/Sma.ipp) with a zero-filled two-sample window returns 1, −1, 1 rad/s in memory. Two fresh passes check timestamps, deltas, iteration count and values. Duplicate and skipped steps and equal and reversed times fail before processing. These are test parameters only.

[Verifier](../../tests/gz12/verify.sh) rejected four environment settings, an extra target, missing host identity and eleven conflicting defines. Project dependencies were replay.cpp, Timer.cpp/.hpp, Sma.ipp/.hpp and Hal Board/FastCode/Time headers. Static ld listed only replay.o. No unresolved symbols, interpreter or dynamic section. Disassembly showed one syscall, exit (60). No device implementation, startup, serial, radio or output backend linked.

### Original scalar replay boundary

- [GyroSensor](https://github.com/Deepak7769/ESP-FC/blob/c76197fadd9609258ebc0bdd0ec2244434267bd3/lib/Espfc/src/Sensor/GyroSensor.cpp#L229-L236) uses Sma conditionally on vector data. Scalar replay excludes acquisition, alignment and the full filter chain. [SensorManager](https://github.com/Deepak7769/ESP-FC/blob/c76197fadd9609258ebc0bdd0ec2244434267bd3/lib/Espfc/src/SensorManager.cpp#L14-L81) initializes devices alongside fusion. The recording lacks valid multi-axis gyro and accelerometer state for estimation.
- [Scheduled control](https://github.com/Deepak7769/ESP-FC/blob/c76197fadd9609258ebc0bdd0ec2244434267bd3/lib/Espfc/src/Espfc.cpp#L95-L181) depends on timer synchronization, gyro health, preLoop and controller acceptance. The harness exercises Timer::check only. It supplies no initialized model or fabricated readiness. Controller and estimator were excluded.
- [Mixer startup](https://github.com/Deepak7769/ESP-FC/blob/c76197fadd9609258ebc0bdd0ec2244434267bd3/lib/Espfc/src/Output/Mixer.cpp#L13-L66) binds drivers and [output](https://github.com/Deepak7769/ESP-FC/blob/c76197fadd9609258ebc0bdd0ec2244434267bd3/lib/Espfc/src/Output/Mixer.cpp#L310-L357) applies physical writes. No isolated memory sink for this path was verified. No dummy mixer, production edits, Gazebo session, board or actuation. Later gates remain closed.

### GZ-12 independent estimator replay

**PASS for standalone Mahony only. GZ-12 remains PARTIAL.** [Revision f2fae3a](https://github.com/Deepak7769/ESP-FC/commit/f2fae3a5e4df5beacd8bb0aa786cf64eef167458) passed [job 161731145298](https://github.com/Deepak7769/ESP-FC/actions/runs/52296090309/job/161731145298). [Fresh evidence](https://github.com/Deepak7769/ESP-FC/actions/runs/52296090309/artifacts/18050871230) for espfc-gz12-estimator-v1, SHA-256 `c311a268dbf4c17c6dc1cffa22d818736c5432913ccd3c9396a2e24cc9d78690`. The earlier Timer/Sma binary remains separate.

[Estimator test](../../tests/gz12/estimator.cpp) calls the six-input [Mahony implementation](https://github.com/Deepak7769/ESP-FC/blob/f2fae3a5e4df5beacd8bb0aa786cf64eef167458/lib/AHRS/src/Mahony.cpp) used by [Fusion](https://github.com/Deepak7769/ESP-FC/blob/f2fae3a5e4df5beacd8bb0aa786cf64eef167458/lib/Espfc/src/Control/Fusion.cpp#L191-L206), with constructor defaults and no gain changes. Synthetic acceleration stays at (0,0,9.81) m/s². At 0, 1000, 2000 and 4000 µs the recorded z rate is 0, 0, 0.2 and 0.2 rad/s with x and y zero. Timer reads test micros(). The first interval uses 1 ms, then measured simulated deltas. Two fresh runs checked all quaternion components in memory, including z within 1e-7 of 0, 0, 0.0001 and 0.0003. Duplicate step, reversed time and premature sample were rejected. This is a numerical regression fixture only.

[Independent verifier](../../tests/gz12/verify-estimator.sh) passed all 17 configuration rejection cases. Only estimator.o linked, with project inputs limited to the harness, Mahony.cpp/.hpp, helper_3dmath.hpp, Timer.cpp/.hpp and Hal declaration/macro headers. Exact code symbol comparison passed. No unresolved symbols, interpreter or dynamic dependencies. Disassembly showed only exit (60) as a syscall. No hardware startup, driver implementation, transport or output path.

### Blocker and bounded remediation

A standalone quaternion does not establish sensor health. [Fusion startup](https://github.com/Deepak7769/ESP-FC/blob/f2fae3a5e4df5beacd8bb0aa786cf64eef167458/lib/Espfc/src/Control/Fusion.cpp#L11-L31) depends on model configuration and sensor timing. [Controller](https://github.com/Deepak7769/ESP-FC/blob/f2fae3a5e4df5beacd8bb0aa786cf64eef167458/lib/Espfc/src/Control/Controller.cpp#L76-L89) checks attitude readiness for level and altitude modes. Neither replay produces that model state. [Mixer](https://github.com/Deepak7769/ESP-FC/blob/f2fae3a5e4df5beacd8bb0aa786cf64eef167458/lib/Espfc/src/Output/Mixer.hpp#L7-L34) owns two concrete ESC driver objects even though updateMixer is public. [Normal update](https://github.com/Deepak7769/ESP-FC/blob/f2fae3a5e4df5beacd8bb0aa786cf64eef167458/lib/Espfc/src/Output/Mixer.cpp#L95-L117) pairs calculation with writeOutput. Calling the calculation alone would leave driver construction and scheduled acceptance unverified.

Keep the full gate closed. A separate design review would need to establish a driver-free model construction path, replay timestamped observations through actual health and scheduling checks, and demonstrate a calculation boundary with no concrete output objects. Require a fresh dependency and binary audit before execution. Do not force readiness, substitute control results or change production behavior under this test scope. No later module started.

## Sequential gates

Require recorded evidence for each gate before advancing. Keep firmware in the repository and simulator assets in the existing simulator workspace.

| Proposed module | Evidence needed to pass |
|---|---|
| GZ-10 Contract | Extend the [architecture](ARCHITECTURE.md) with versioned fixtures for units, axes, validity, rotor identity, input source, session, configuration digest and step. Reject incompatible or ambiguous fixtures. |
| GZ-11 Isolation | Define a distinct host target and artifact identity. Audit startup, normal, fault, reset and alternate output paths. Require link evidence excluding physical drivers and negative tests that reject mixed production/test configurations. |
| GZ-12 Firmware replay | Trace recorded observations through real sensor processing, estimation, controller and mixer to memory only. Verify sample ordering and simulated clock use across [scheduled work](https://github.com/Deepak7769/ESP-FC/blob/a41649334b787cf5191f96987bb07f3cd3efc470/lib/Espfc/src/Espfc.cpp#L95-L181). Record substituted components and reproducible traces. |
| GZ-13 Bridge faults | With fixtures only, accept one finite bounded reply per matching session and step. Measure wall-clock delays before setting deadlines. Inject malformed, late, duplicate and stale traffic, pause, reset, disconnect and process loss. Bridge and model must independently clear demand, latch stopped and require a fresh session. |
| GZ-14 Virtual physics | Verify the model consumes virtual demand and expires it independently. Check signs, units and rotor mapping with isolated fixtures. Document model assumptions and reject unsupported fidelity claims. |
| GZ-15 Host closed loop | Start paused at zero demand. Record a causal trace from Gazebo observation through actual firmware logic to changed physics and the next observation. Compare a zero-demand control run. Repeat fault tests with the observer absent. Replay alone cannot pass. |
| GZ-16 Board readiness | Separate review only. Require owner identification and an independent isolation plan before proposing any board-specific work. No physical session authorized. |

## Board decision

No board information is needed for GZ-10–15. For GZ-16 the owner must identify the **flight controller** by board and module markings, revision, schematic or pin map, USB/serial interface, power sources and attached circuits. A transmitter model or port name is insufficient. Require a dedicated isolated board with no ESCs, servos, propulsion supply, propellers or radio link.

Any future physical phase needs explicit authorization, a separately identified test image, independent review of bootloader and pin behavior, measured output isolation through boot/reset/faults and measured transport timing including stalls and reconnects. Host timing cannot establish board timing. Missing evidence keeps hardware blocked. This review established no build, runtime, hardware, stability or flight result.
