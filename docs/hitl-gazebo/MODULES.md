# Gazebo bench module ledger

[Architecture](ARCHITECTURE.md) · [Design receipt](https://github.com/Deepak7769/ESP-FC/commit/e890b2b68630eccf6576ab1be7461ac6806c49a2)

GZ-00 through GZ-02 are complete. Next is GZ-03, pending a separate start instruction. Each module requires all preceding gates. File names after GZ-00 are proposed relative to Downloads/HITL Simulation. Keep durable design and progress here on hitl-gazebo-modular. Never put firmware in the simulator workspace.

| ID and title | State | Requires | Goal and deliverables | Acceptance criteria | Completion gate |
|---|---|---|---|---|---|
| GZ-00 Architecture | Complete | Master baseline | Define boundaries and roadmap in ARCHITECTURE.md and MODULES.md | Pinned source, setup alternatives, dependencies and safety limits documented | Both documents readable on branch with Markdown-only diff |
| GZ-01 Gazebo setup in Downloads | Complete | 00 | Establish isolated environment, setup guide, launcher and version record in setup/README.md, setup/start.ps1, evidence/environment.txt | Record Windows build, CPU, capacity, WSL and GPU readiness or supported fallback. Launch stock empty world from quoted workspace path, advance clock, pause, close and relaunch without devices | Save versions, two launch logs and GUI evidence. Block on rendering or path failure |
| GZ-02 Bench isolation and stop behavior | Complete | 01 | Constrain runtime with safety/policy.yaml and tests/isolation.md | Audit device access, network exposure and plugins. Exercise stopped startup, timeout, crash and restart with dummy data | Record negative tests proving no device route and no automatic resume |
| GZ-03 Scenario configuration | Planned | 02 | Establish one validated source in config/schema.json and config/f450.json | Resolve one digest across consumers. Reject invalid units, missing provenance, duplicate rotor IDs and mismatches | Archive valid manifest and rejection report |
| GZ-04 Virtual F450 and sensors | Planned | 03 | Represent passive aircraft in worlds/bench.sdf and models/f450/model.sdf | Check gravity, axes, rotor labels, stationary readings and sample timestamps against declared tolerances. Label assumed mass and inertia | Save reference traces and uncertainty table. No physical fidelity claim |
| GZ-05 Simulator interface and mock endpoint | Planned | 04 | Specify messages and replay fixtures in interface/contract.md and fixtures/session.jsonl | Match steps and digest. Inject corrupt, stale, repeated, nonfinite and late responses plus bridge loss. Verify model-side expiry and zero virtual demand | All fault traces show latched stop and fresh-session recovery only |
| GZ-06 Telemetry and replay | Planned | 05 | Capture truth, samples and response separately in telemetry/schema.json and tests/replay.md | Verify timestamps, loss counters, timing distributions and replay tolerance. Saturate observer queue and disconnect consumer | Publish measured timing budget, drops and replay comparison. Block if observer stalls simulation |
| GZ-07 Read-only dashboard | Planned | 06 | Visualize session in ui/index.html and tests/dashboard.md | Show mock identity, units, validity, age, stop cause and digest. Freeze stream and verify stale warning. Inspect for command routes | Save normal and failed screenshots plus read-only audit |
| GZ-08 Portability and regression | Planned | 07 | Separate platform launchers from shared scenarios in tests/matrix.md and tests/regression.json | Repeat seeded scenarios after clean restart and compare with reference traces. Record platform-specific graphics and timing differences | Require primary environment pass. Mark untested platforms explicitly and withhold portability claims until second environment passes |
| GZ-09 Operator guide and readiness review | Planned | 08 | Package reproducible walkthrough, cleanup and evidence in README.md and evidence/index.md | Independent walkthrough covers startup, stop, fault recovery, replay and shutdown with hardware absent | Record bench-only verdict and remaining gaps. Physical HITL remains blocked under separate review |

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
