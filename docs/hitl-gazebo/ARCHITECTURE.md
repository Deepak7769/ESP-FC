# F450 educational Gazebo bench | GZ-00

Design only. [Module gates](MODULES.md) control progression. The first deliverable is a disconnected simulation with a mock endpoint. Hardware-in-the-loop (HITL) would require a real controller exchanging samples with a virtual aircraft. No such capability or safety approval is claimed.

## Why isolate the bench

Baseline [master cbd33f7](https://github.com/Deepak7769/ESP-FC/tree/cbd33f70adf87a40b060a22582e7c421fd364b05). [Task entry](https://github.com/Deepak7769/ESP-FC/blob/cbd33f70adf87a40b060a22582e7c421fd364b05/src/main.cpp#L64) drives [sensor, controller and mixer scheduling](https://github.com/Deepak7769/ESP-FC/blob/cbd33f70adf87a40b060a22582e7c421fd364b05/lib/Espfc/src/Espfc.cpp#L95-L153). [Mixer startup](https://github.com/Deepak7769/ESP-FC/blob/cbd33f70adf87a40b060a22582e7c421fd364b05/lib/Espfc/src/Output/Mixer.cpp#L13-L66) attaches pins. [Output paths](https://github.com/Deepak7769/ESP-FC/blob/cbd33f70adf87a40b060a22582e7c421fd364b05/lib/Espfc/src/Output/Mixer.cpp#L310-L357) write and apply values. A host stop cannot guarantee silent pins. The [Webots comparison](https://github.com/Deepak7769/ESP-FC/compare/cbd33f70adf87a40b060a22582e7c421fd364b05...c0ac3ad3b9fe8039bdb2594dde26238d4f69505c) is reference only. No inherited endpoint, protocol compatibility or test credit.

## Free environment options

Use the existing Windows Downloads folder named **HITL Simulation** for simulator launchers, scenarios and evidence only. Quote paths. Keep firmware out. System packages and distribution files live in their normal locations.

1. Prefer WSL 2 with Ubuntu 24.04 amd64, Gazebo Jetty via [Ubuntu packages](https://gazebosim.org/docs/jetty/install_ubuntu/), and WSLg for graphics. Ubuntu has [primary Gazebo support](https://gazebosim.org/docs/jetty/install/). WSL is a compatibility layer requiring its own smoke test. [Microsoft GUI requirements](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps) include Windows 10 build 19044+ or Windows 11 and matching graphics drivers. Check virtualization, free space, permissions and graphics before installation. Keep server and clients together in Linux.
2. [Native Windows 11 via Pixi](https://gazebosim.org/docs/jetty/install_windows/) avoids virtualization but is experimental. The official environment requires a space-free path. Use a separate approved environment location only if needed, retaining the Downloads workspace. Verify Qt and plugin loading independently.
3. Native Ubuntu 24.04 amd64 is the reference fallback on an existing Linux machine. Avoid repartitioning this laptop. Headless server checks isolate GUI faults but cannot pass the GUI gate. No paid service, ROS dependency or USB forwarding required.

## Ownership and data flow

- A validated scenario manifest pins simulator version, world, model revision, seed, step, sampling rates, units, coordinate transforms and Quad X rotor identities. Record unknown physical parameters as assumptions with provenance. Reject missing or conflicting values. Embed the resolved manifest digest in every session and log. Never synchronize by writing controller settings.
- Gazebo alone owns physics and simulation time. World → sensor adapter → versioned observation → mock or recorded fixture → virtual response validator → Gazebo model only. Keep ground truth separate from noisy samples. Use right-handed east/north/up world and forward/left/up body frames, SI units and explicit quaternion order (w,x,y,z). Test transforms at boundaries. No control algorithm.
- Keep Gazebo Transport inside a private local simulation environment. Restrict external traffic at the host boundary. A topic namespace alone is insufficient isolation. Exchange schema version, session ID, configuration digest, step sequence, simulation timestamp, validity and payload. Responses echo session and step. Accept one matching finite, bounded response per step. Start paused with zero virtual demand.
- Use host monotonic time for liveness, simulation time for plots. On timeout, disconnect, invalid data, duplicate, pause or reset, clear pending input, invalidate session and latch stopped. Enforce expiry inside the model as well as the bridge. Require explicit fresh start. Never replay the last response. Define deadlines from measured host timing before interactive use.
- A bounded observer queue feeds logs and a read-only UI. Show source, freshness, drops, latency, real-time factor (simulated seconds per wall second), stop reason and configuration identity. Observer failure must never stall physics or grant command authority. Compare replay within recorded tolerances.
- Physical controller stays disconnected and unpowered. No device access, radio, arming, flashing, motor tests, ESCs, servos, propulsion power or propellers. Any future physical phase needs separate owner authorization, independent review of output exclusion across boot, reset and faults, physical isolation and measured evidence. Stop if any proof is missing. Simulation cannot certify flight readiness.

## GZ-10 | Disconnected observation contract v1

[Profile](gz10/profile.json) and [reference capture](gz10/reference.jsonl) define a closed host conformance test. No simulator, live session, firmware, device, response or command channel participates. The synthetic source supplies one stationary marker. Rotor names identify corners in body coordinates only, with no output mapping.

World XYZ means east, north, up. Body XYZ means forward, left, up. Both frames are right-handed. Position is world XYZ in metres. The two valid samples share session static-01 and the Git blob ID of the exact profile bytes (UTF-8, LF, final newline). This digest identifies the test configuration only. Simulation time starts at zero and advances 1,000,000 ns per step. Require steps 0 then 1 exactly once. Valid means the entire position is present and usable. Invalid or missing data rejects the whole capture.

[Validator and mutation tests](gz10/contract.cjs) compare both complete texts against independently constructed canonical strings before accepting anything. Preserve field order, two-space profile indentation and compact JSON lines including final LF. This deliberately rejects even equivalent alternate encodings, duplicate keys and unknown fields. Use Git blob text without checkout newline conversion. Only this reference session and these values qualify. A changed profile needs a separately reviewed contract. No general log import or live freshness guarantee.

Host check from repository root with Node.js on LF files

```sh
node docs/hitl-gazebo/gz10/contract.cjs
```
