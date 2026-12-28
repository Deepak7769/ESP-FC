# Gazebo bench module ledger

[Architecture](ARCHITECTURE.md) · [Design receipt](https://github.com/Deepak7769/ESP-FC/commit/e890b2b68630eccf6576ab1be7461ac6806c49a2)

GZ-00 through GZ-09 are complete within the passive bench scope. Each module requires all preceding gates. File names after GZ-00 are proposed relative to Downloads/HITL Simulation. Keep durable design and progress here on hitl-gazebo-modular. Never put firmware in the simulator workspace.

| ID and title | State | Requires | Goal and deliverables | Acceptance criteria | Completion gate |
|---|---|---|---|---|---|
| GZ-00 Architecture | Complete | Master baseline | Define boundaries and roadmap in ARCHITECTURE.md and MODULES.md | Pinned source, setup alternatives, dependencies and safety limits documented | Both documents readable on branch with Markdown-only diff |
| GZ-01 Gazebo setup in Downloads | Complete | 00 | Establish isolated environment, setup guide, launcher and version record in setup/README.md, setup/start.ps1, evidence/environment.txt | Record Windows build, CPU, capacity, WSL and GPU readiness or supported fallback. Launch stock empty world from quoted workspace path, advance clock, pause, close and relaunch without devices | Save versions, two launch logs and GUI evidence. Block on rendering or path failure |
| GZ-02 Bench isolation and stop behavior | Complete | 01 | Constrain runtime with safety/policy.yaml and tests/isolation.md | Audit device access, network exposure and plugins. Exercise stopped startup, timeout, crash and restart with dummy data | Record negative tests proving no device route and no automatic resume |
| GZ-03 Scenario configuration | Complete | 02 | Establish one validated source in config/schema.json and config/f450.json | Resolve one digest across consumers. Reject invalid units, missing provenance, duplicate rotor IDs and mismatches | Archive valid manifest and rejection report |
| GZ-04 Virtual F450 and sensors | Complete | 03 | Represent passive aircraft in worlds/bench.sdf and models/f450/model.sdf | Check gravity, axes, rotor labels, stationary readings and sample timestamps against declared tolerances. Label assumed mass and inertia | Save reference traces and uncertainty table. No physical fidelity claim |
| GZ-05 Simulator interface and mock endpoint | Complete (passive indicator) | 04 | Specify messages and replay fixtures in interface/contract.md and fixtures/session.jsonl | Match steps and digest. Inject corrupt, stale, repeated, nonfinite and late responses plus bridge loss. Verify model-side expiry and zero virtual demand | All fault traces show latched stop and fresh-session recovery only |
| GZ-06 Telemetry and replay | Complete (passive dataset) | 05 | Capture truth, samples and response separately in telemetry/schema.json and tests/replay.md | Verify timestamps, loss counters, timing distributions and replay tolerance. Saturate observer queue and disconnect consumer | Publish measured timing budget, drops and replay comparison. Block if observer stalls simulation |
| GZ-07 Read-only dashboard | Complete (offline replay) | 06 | Visualize session in ui/index.html and tests/dashboard.md | Show mock identity, units, validity, age, stop cause and digest. Freeze stream and verify stale warning. Inspect for command routes | Save normal and failed screenshots plus read-only audit |
| GZ-08 Portability and regression | Complete (primary only) | 07 | Separate platform launchers from shared scenarios in tests/matrix.md and tests/regression.json | Repeat seeded scenarios after clean restart and compare with reference traces. Record platform-specific graphics and timing differences | Require primary environment pass. Mark untested platforms explicitly and withhold portability claims until second environment passes |
| GZ-09 Operator guide and readiness review | Complete (automated passive walkthrough only) | 08 | Package reproducible walkthrough, cleanup and evidence in README.md and evidence/index.md | Independent walkthrough covers startup, stop, fault recovery, replay and shutdown with hardware absent | Record bench-only verdict and remaining gaps. Physical HITL remains blocked under separate review |

For every future gate record date, environment, artifact revision or digest, acceptance evidence, deviations, reviewer and pass or blocked decision here. Redact machine identifiers. A blocked gate halts progression. No gate authorizes hardware work or firmware changes.

## GZ-01 receipt · 2026-12-28 · PASS

Reviewed by Codex against 02c0fc939ce5c75c3c3e10f37e9b3a88b8b8f910. Windows 11 build 26300.10253, WSL 2.7.13.0, WSLg 1.0.73.2, dedicated Ubuntu 24.04.5 amd64, Jetty 1.0.0-2~noble, Gazebo Sim 10.8.0. Mesa llvmpipe software OpenGL 4.5 rendered the grid and controls in both inspected GUI captures. No GPU or real-time claim.

Ran `./setup/start.ps1 -Verify` twice from the quoted Downloads workspace. Stock empty.sdf, unprivileged user, loopback-only network namespace. Both sessions closed cleanly. Times below are simulation seconds.

| UTC evidence directory | Running | Paused samples two seconds apart |
|---|---|---|
| evidence/20261228T104851Z | 0.875 → 2.520 | 2.870 → 2.870 |
| evidence/20261228T104924Z | 0.892 → 2.551 | 3.002 → 3.002 |

Local launch.log, gazebo.log, gui.png, control replies and raw clock samples per run. Local evidence/environment.txt includes setup and evidence hashes. Its SHA-256 is `f2acc5fc6a3b2cabd921813e88d972d46a5d77ae83c2f9f7ef00ddd65b5f0780`. Earlier diagnostics excluded after fixing WSL argument forwarding and interrupting the whole Gazebo process group. No hardware, firmware or subsequent module work.

## GZ-02 receipt · 2026-12-28 · PASS (isolated dummy only)

After [GZ-01](https://github.com/Deepak7769/ESP-FC/commit/1a5fe7368909161b50f13968441a1c71e98d4739), two cold runs printed PASS GZ-02. GZ01-Noble, unprivileged private network namespace, only loopback down, no TCP/UDP endpoints. No Gazebo plugins loaded. Both workers per run retained only anonymous pipes. Seccomp denied /dev/null, file open and INET/Unix socket creation with EPERM.

Startup zero. Withheld reply and idle expired to zero. SIGKILL at dummy 0.25 produced EOF and zero, exit -9. Restart stayed stopped, stale tokens rejected, explicit new session required. Invalid input stopped again.

Scope and deviations — executable test embedded in Markdown. Trusted supervisor, worker-only syscall filter. 150 ms fixture only. No Gazebo integration, hardware or firmware. Launcher and namespace diagnostics excluded. Local SHA-256 receipts follow.

- safety/policy.yaml `84ad57a9676a387b727c6d83782864a036bd021a011cd7431113b96cacf31fc3`
- tests/isolation.md `6a49f625d238b8518d491ba56c97ba10ff196ee19cb606cc22e53737064fa19a`

## GZ-03 | Scenario configuration

Follows [GZ-02](https://github.com/Deepak7769/ESP-FC/commit/353a7aea0fe2ed1e7a0355cae0eb0b6ed4c44edc). From the HITL Simulation root run `wsl.exe -d GZ01-Noble -u gzsim -- python3 -B evidence/GZ-03/verify.py`. Draft 2020-12 schema checked. Both session and log fixture readers matched the exact file SHA-256. Archive checked byte for byte. All 41 negative cases rejected, including 30 required-field omissions, invalid units, blank provenance, duplicate rotor labels, inconsistent timing, wrong quaternion order, world hash mismatch, extra field, invalid seed, duplicate key and a separately valid changed seed against the original digest.

Fixed illustrative passive profile, 0.001 s step, 100 Hz observations and 50 Hz logs. Only seed and label order vary. GZ-01 version and world pins taken from environment.txt. No physical model, fidelity claim, running Gazebo consumer, firmware or hardware test. Whitespace changes identity. Local SHA-256 receipts follow.

- config/f450.json and evidence/GZ-03/manifest.json `5476fecbb99533a699b3c1344d9d0081d4f2cc5db4c55f97f89c230d8da1e83c`
- config/schema.json `421d71b749fea4eb34672a7762c979435d52be5da2af6efac5876a50628a0d6d`
- evidence/GZ-03/rejections.json `e58ed73df426e3df1584e1152a3600a07be20a0c025a0b9c3f9477252f9abe66`
- evidence/GZ-03/verify.py `e3a98865afaafa505903d8744cedf4099337f380f1603ffcef7c442ad2c1bc98`

## GZ-04 receipt · 2026-12-28 · PASS

Codex reviewed against [GZ-03](https://github.com/Deepak7769/ESP-FC/commit/58282ebcc0fdc671e74315a5f61fab3fd8da6927). WSL2 GZ01-Noble, Jetty 10.8.0 headless, private loopback only. Local tests/gz04.py launches worlds/bench.sdf with models/f450/model.sdf. See evidence/GZ-04/uncertainty.md for invocation and assumptions. GZ-03 empty-world profile unchanged and validated as input. Separate scenario pins passive dynamics and full-rate diagnostic capture.

321 samples each from stock IMU and altimeter at 1 ms then 10–3200 ms every 10 ms. Explicit paused multistep corrected an unbounded diagnostic run. Drop speed −0.981 m/s at 100 ms. Checked gravity through 150 ms, FLU marker signs and identity ENU alignment. Contact still settling at 1.6 s. At 2.80–3.20 s specific force +9.81 m/s² up, zero angular rate and vertical speed, relative height −0.20 m within 1e−5 SI. No rotated or lateral motion test. Invented box inertia and mass. No physical fidelity, hardware, firmware or powered flight.

- Scenario SHA-256 `5f0972948981a53db6e8b6f4e5ff990ced2f66843fe6ce5e9cfd875966fdbb78`
- evidence/GZ-04/reference.json `60018738193e10157684b169a27c5573010076daef9d268c89d66aba515d1bd3`
- evidence/GZ-04/uncertainty.md `83fb4edd11eacce2893ccd333375dd4731dae98e58396cc31d4bfc8f75c058d3`

## GZ-05 receipt · 2026-12-28 · initial PARTIAL (superseded below)

GZ-04 baseline dba9c1ba22872fba05536f3f8d01e6aa4477aa92. [Contract and replay instructions](interface/contract.md) committed at 52c579e478828befb69e78edd054b2573ec81615. Local GZ01-Noble Python replay only. Verified GZ-03 manifest and GZ-04 scenario pins, then 320 matching observation/reply pairs. All 23 fault traces latched zero, rejected replay and session reuse, and accepted a fresh session. Causes were 15 invalid, one unsolicited, four expired, one each disconnect, pause and reset. Includes simulated endpoint silence and real one-shot child bridge exit. Python sink observed expiry 150.159336 ms from request in that run (150 ms lease).

No Gazebo model watchdog was exercised. Model-side expiry remains unverified and blocks full acceptance. Passive replay only, no live Gazebo connection, firmware, hardware or powered model.

Local SHA-256 records

- interface/replay.py `54ca7ee2c9f3f5d3b4c147cb24a4f4d8977a413f23c8caf565a134097464bf15`
- fixtures/session.jsonl `27ce8f13716bd5af9f06cb89e21befe662d4d2a404efc92e6df80cbef107b887`
- evidence/GZ-05/results.json `0b89c3c90e80647e0b9628c565f28f7224e38cde65f20e1161355e52c8a2a903`

## GZ-05 completion · PASS (passive indicator only)

[Gazebo model trace and verification](GZ05-model.md) committed at 3a0975b7a39f8df1d00afe9bdc4edaa0cfabe29e. Prior offline evidence hashes unchanged. In Jetty 10.8.0 a model-attached system on a static F450 independently expired its dummy state at 150.032340 ms from request after sender exit. Zero persisted through silence, replay and reused ID. Fresh B recovered, explicit disconnect cleared B, fresh C recovered and a duplicate cleared C. Server exited cleanly. This closes the model expiry gap for non-actuating mock state only. No live controller, powered model or hardware validation.

## GZ-06 receipt · 2026-12-28 · PASS (passive dataset only)

Follows GZ-05 model evidence 3a0975b7a39f8df1d00afe9bdc4edaa0cfabe29e. Local entry point from HITL Simulation

~~~powershell
wsl.exe -d GZ01-Noble --exec unshare -n -- sh -ec 'ip link set lo up; exec runuser -u gzsim -- env -i HOME=/home/gzsim PATH=/usr/bin:/bin GZ_IP=127.0.0.1 GZ_PARTITION=gz06 python3 -B telemetry/capture.py'
~~~

Jetty 10.8.0, isolated loopback, non-root, two seed-42 starts of passive GZ-04 bench with PosePublisher added. Scene stream initially missed grid points. Per-model stamps resolved this. Each run recorded 320 each of ENU pose, FLU IMU and altimeter, then 320 offline GZ-05 dummy replies via fixture endpoint and Sink, final stop end at zero. Eight separate JSONL files validated and reread. Exact 10–3200 ms grid at 10 ms intervals, increasing host monotonic times per stream. Maximum absolute A/B component error and sensor/reference error 0 against 1e-6 tolerance. Independent z minus 0.24 m vs altimeter max 9.889522220030145e-7 m. Exact framed fixture match.

Each run captured 960/960 live records in 1024 slots. Undrained stress queue retained 8, dropped 472 full and 480 disconnected (in-process disconnect after offer 480). Both reached 3200 steps and exited cleanly. Measured p50/p95/p99/max ns

| Metric | A | B |
|---|---|---|
| Both queue offers with bookkeeping, budget <10000000 | 960/4535/6642/52299 | 960/4591/6512/59633 |
| Truth arrival interval | 9996399/10203557/10242498/10346123 | 10002344/10225480/10350727/10416181 |
| Offline mock round trip | 59102/105090/209432/288541 | 59919/97572/165069/771724 |

Observed simulated/wall ratios 1.000050 and 0.999991 over 3.19 s simulated. No observed observer stall. Short diagnostic trials only. No live controller, physical transport disconnect, actuation, hardware or real-time readiness claim.

Local SHA-256 pins (results includes instrumented world and eight stream hashes)

- telemetry/capture.py `507715bbbe3c9b6d9f6116f7921302c819f39e7a2361d34a63f749287e700653`
- telemetry/schema.json `0bb1c51ec8f8d56e74bf5e763575f1816464e9b8fc187dc71e94341799ece8b2`
- tests/replay.md `13c4f4b34be478dd1515ff2f24622083132966bdd68f10d1297eb0079158b9cd`
- evidence/GZ-06/results.json `091b90ea7f56e491a023ff29578aeb3c6c8bf1b7acc98d5a08dd9a9e826b5bbf`


## GZ-07 gate — passive replay only

Local ui/pack.cjs verified the pinned GZ-06 receipt and four run A stream hashes. Joined 1,280 records into 320 frames. ui/index.html displays mock identity, manifest SHA-256, validity, age, stop cause, SI sensor values, altitude history, separate truth and recorded observer statistics.

Ran node ui/pack.cjs and node tests/dashboard.cjs. Initial browser stalls tripped stale. After adjusting canvas options, default headless Chrome 159.0.8154.113 passed offline. Inspected all three 1120 × 850 screenshots in evidence/GZ-07. Normal step 105, clean end 320 at 3.2 s, injected 850 ms delay after step 120. Stale observed at 271 ms (250 ms display threshold), failed screenshot at 296 ms. Readings cleared and stayed invalid after late delivery. Browser scheduling can delay or trigger warnings.

Read-only audit in tests/dashboard.md. Source review found no command or device routes. CSP blocks connections and forms. Six local page requests across two loads, only HTML and two local scripts, no page errors. Failed view fit 390 CSS px. No live controller, powered model or hardware verification.

Local SHA-256 pins

```
dashboard.js ded9b92ca60045f4d9bd4c7c020f3709701574ab4de078ef17929107ff0375e9
index.html 06ac6e430a131255a4cf152ad77886a2f44893f04cc731d23e9557a0f125cb68
pack.cjs cc941a604c9ee7f82c2e3b1c05d538265e942593a147dc2cf9f57dc3015e367a
replay.js d4c1cf0fbd880df17c809d6bc0e10d7918e4626c2757a34dce20c2783b74c737
dashboard.cjs efbe9562053994f30308e0f5414548ee246e50eea3412a4f0e9d5ce30b61e96b
dashboard.md bde1183ebbd1b592deda8ea475816dbd78cf3c8afeb5e99bbad09cf937cb41b9
end.png 75395d0d16278c36f5035e40be5bc23de090500903a7fcfca39b596224750693
failed.png 6ec7218e673963a9cc5000890689743805953bda482f3ff7b6ecfd46933a6366
normal.png 670197765029b8d52b2f99cd56cf71e2e25513ca3814a3c6b7d91c1202c073ea
```

## GZ-08 receipt · 2026-12-28 · PASS (primary only)

Local tests/gz08.ps1 on Windows with dedicated GZ01-Noble WSL2, Jetty 10.8.0, isolated loopback and non-root capture. Two clean server starts, seed 42. Both matched GZ-04 sensors and pinned GZ-06 A/B pose, IMU, altimeter and offline mock traces. All 2,560 rows matched with zero maximum component difference at 1e-6 tolerance, host timestamps excluded. Both ended at zero. Dashboard files hash checked only.

Headless real-time factors 1.000002 and 1.000056. Maximum host pose gaps 10.409 and 10.594 ms. Prior GUI software llvmpipe only. No GPU, deadline, hardware or portability claim. Alternate environments untested. Local matrix records limitations and reproduction.

SHA-256
```
tests/matrix.md ddfd1d19defb63c1d92919d5773d76918077631b267a95bb07f2245bb7615b5e
tests/regression.json 9c64956abfac90be2ff088db251644afab3db9d9ef615d692927979d0b0a2215
tests/regression.py 4490777f3f4dd9ee7898cf9bdc477860e5f15f3738944146888d1e5c399e9bde
tests/gz08.ps1 38d2473c0bf5c91d99be917efe3af325b734d4504952816752f0bb63ee53e314
evidence/GZ-08/tmpiqla_fcp/comparison.json bc968b3632c8fbdb933b83396a02ea7fe4299239b8f942d0dd459931561460ac
```

## GZ-09 | Passive operator walkthrough

Local Start Simulation.bat launches the unpowered bench with a temporary scene broadcaster and separate offline Chrome replay. README.md and evidence/index.md cover operation and recovery. Primary Windows/WSL2 only.

Batch --check saw no Windows ports, received bench sample from an in-memory mock and disconnected. Two visible-window and clock checks reached replay archive. Injected Gazebo failure yielded WSL/Node exits [1, 0], restart and shutdown [0, 0]. No gzsim processes before or after. Separate offline dashboard test passed with six local requests and stale at 265 ms on frame 120. Automated evidence only, no independent human sign-off.

Manual COM diagnostics are receive-only and independent. No device opened, firmware integration, live replay feed, powered model, stability, GPU or hardware acceptance. Physical HITL remains blocked pending separate interface, timing, fault and output isolation review.

Local SHA-256
```
Start Simulation.bat caab7015046a46674631d9dedf69d0a913cf99251b7854e0b35a0bdf85654773
setup/operator_panel.py b53e55beec253a0c35815ea8fd199336a0cd0108a68ea7f48c1f155e65f3acd9
setup/bench.py 3c71408f7677d3ceb33e40d9d9b48b1abd436822711117f1af258da7edea7c61
ui/window.cjs 92fbb32129d9d6d7605ddd9347a9543364fcfef9cacc4d15acdbe2024879de4b
README.md fc378b3db8548fc513635aa773034fe43a73066d76ec49ead31a32e47b93d9c0
evidence/index.md 1d2efa62c638769e03394ee8f65dd78bb88f4e47c74c306e0fd02dfc4cbb7a6b
evidence/GZ-09/check.txt aaddb5adf612f592639512319ecf6b34874e64fb1ac9614b5484c64f20364df4
evidence/GZ-09/normal.png ca9d41c2323e312ddbc396d6e1f14bd18ee1bb01f31361580743cf071246768d
evidence/GZ-09/failed.png 2306844f285f1694dbc22c5f973af2a8dd22557f72399ab5a28a0a2da532e578
evidence/GZ-09/end.png 3435811b5c30a4d34f66146a2a544f3115c4e52080d41e7e25d1dfa280eadc35
```
