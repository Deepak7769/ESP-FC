# Gazebo firmware integration readiness

Reviewed [a416493](https://github.com/Deepak7769/ESP-FC/blob/a41649334b787cf5191f96987bb07f3cd3efc470/docs/hitl-gazebo/MODULES.md) on `hitl-gazebo-modular`. Architecture review only. **Proceed with disconnected design. Closed-loop testing and hardware use remain blocked.** GZ-10 and GZ-11 evidence follows. Later gates remain unverified.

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
