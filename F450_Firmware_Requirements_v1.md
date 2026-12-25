# F450 flight firmware • v1.0 requirements and AI agent brief

**Decision:** Implement Approach C. Modify ESP-FC in place, preserve its hardware support and adapt selected Betaflight concepts. The first aircraft uses three classic ESP32 development boards. The flight-controller project must continue to support all six ESP-FC hardware targets.

**Status:** Requirements and engineering plan. No implementation, benchmark or flight result is implied. The six goals below are confirmed. The individual mode selections, telemetry fields and test methods are the proposed v1 defaults. Record any changes explicitly.

## 1. Start here

You are the implementation agent. Treat this document as the project brief even if you have no previous chat history.

1. Inspect the workspace, local project instructions, existing changes, target definitions and upstream revision. Preserve user work. If the workspace contains only Betaflight, locate or obtain the ESP-FC base before modifying firmware.
2. Establish a reproducible baseline. Record the exact commit, toolchain, dependency versions, build results for all six FC targets and native test results. Distinguish pre-existing failures from regressions.
3. Map each requirement to existing code, gaps and tests. Start with a small, independently testable change. Avoid a wholesale directory rewrite because it makes regressions and upstream merges harder to review.
4. Keep the main firmware usable between changes. Document interfaces, tests, measurements, unresolved risks and the next task at each milestone. Never claim a physical test based on compilation or simulation.
5. Keep hardware operations separate from code changes. Obtain operator approval for live hardware tests. Remove propellers for bench motor checks. Do not conduct unattended flight tests.

## 2. Architecture decision

The owner selected **Approach C**. This table preserves the original comparison.

| Parameter | Approach A | Approach B | Approach C — Your idea |
| --- | --- | --- | --- |
| Foundation | Betaflight | ESP-FC | Modified ESP-FC |
| Architecture | Betaflight | ESP-FC | Betaflight-inspired |
| Hardware drivers | Betaflight | ESP-FC | ESP-FC |
| PID controller | Betaflight | ESP-FC | Adapted Betaflight algorithms |
| Scheduler | Betaflight | ESP-FC | Customized for ESP32 |
| Hardware focus | Multiple MCUs | ESP32 | ESP32 |
| Wi-Fi | Requires integration | Existing | Retained |
| ESP-NOW | Requires integration | Existing | Retained |
| Development difficulty | High | Low | Medium to very high |
| Customization freedom | High | High | Very high |
| Maintenance responsibility | Shared with upstream | Shared with upstream | Primarily yours |
| Development potential | High | High | High, depending on implementation |

**Why C:** ESP-FC already provides a path to the selected boards, sensors and PWM outputs. Adapting individual control features lets us compare each change against a working baseline. The trade-off is responsibility for maintaining those adaptations and validating their interactions.

**Interpretation:** ESP32 is the first implementation platform. Keep scheduling policy portable and isolate timers, core assignment and peripheral access in platform code. Retain Wi-Fi and ESP-NOW where supported. The primary pilot link uses RA-02 LoRa. Do not require wireless services for normal FC operation or expand them at the expense of the six goals.

## 3. First-release objectives and evidence

| ID | Outcome | Required implementation | Evidence to collect |
| --- | --- | --- | --- |
| P1 | Smooth, stable flight | Calibrated IMU, attitude estimation, filtering, roll/pitch/yaw rate control, smooth inputs, configurable PID and rates, Quad X mixing, PWM outputs and consistent timing | Log command versus response, vibration, oscillation, output saturation and loop jitter under representative payload and battery conditions |
| P2 | Angle mode | Configurable inclination limit, level reference calibration, roll/pitch self-leveling and smooth mode entry and exit | Measure peak tilt, overshoot, settling time and residual angle after stick release. Horizontal drift is a separate P4 metric |
| P3 | Altitude hold | Fuse BMP280 and MPU6500 data, estimate relative height and vertical speed, capture selected height, handle climb/descent commands and degraded data | Measure height error against an independent reference, drift over time and transients during engagement and release |
| P4 | Low-drift position hold | Use GPS, heading, IMU and altitude estimates. Manage the position reference, horizontal velocity, drift correction, GPS quality and degraded operation | Measure horizontal error, worst excursion and vertical error against an independent reference. Test invalid, stale and recovered fixes |
| P5 | Additional flight modes | Select modes and profiles from configurable inputs, enforce sensor prerequisites, reject incompatible selections and report the active state | Test every supported transition, invalid request and sensor-loss case |
| P6 | Additional telemetry | Report flight, sensor, power, radio, GPS and system status with configurable rates | Verify source, units, freshness, accuracy and link load. Compare control latency and loss with telemetry enabled and disabled |

### Performance targets to agree before acceptance

The owner wants minimum practical error and drift. Numeric pass limits have not been specified. Propose limits after baseline measurements and confirm them with the owner before declaring flight acceptance. Record test duration, repetitions, wind, surface, altitude, payload, battery condition, firmware revision and reference instrument. Report typical, 95th-percentile and worst observed error where appropriate.

For P4, start outdoors with the existing NEO-6M. A compass measures heading, not horizontal position. A downward rangefinder measures ground clearance. Optical flow can improve ground-relative velocity estimation but can still drift. If measured performance misses the agreed target, evaluate optical flow with a rangefinder or higher-accuracy GNSS. Specify separately if indoor hold is required. Do not promise centimetre accuracy or use the GPS output as its own ground truth.

## 4. Three applications and communication

| Application | Hardware | Responsibilities |
| --- | --- | --- |
| TX • handheld transmitter | ESP32 #1, two PS2 joysticks, RA-02 and antenna | ADC calibration, center and endpoint checks, deadband, input validation, pilot commands, mode controls, telemetry reception and diagnostic output |
| RX • onboard receiver | ESP32 #2, RA-02 and antenna | Validate commands, track link quality and age, reject corrupt or stale data, forward commands and return telemetry |
| FC • onboard flight controller | ESP32 #3, sensors and four ESCs | Independently monitor receiver freshness, estimate vehicle state, run controllers, manage modes, drive motors and publish telemetry |

Use a bidirectional **433 MHz RA-02 link** between TX and RX and **CRSF over UART** as the preferred RX–FC interface. Use USB/serial MSP and CLI for local diagnostics. Keep shared packet definitions versioned. Verify CRSF channel, telemetry and loss semantics against the chosen implementation. Preserve compatibility with independent receivers.

Give control messages priority over telemetry. Measure end-to-end latency, jitter, command age and packet loss. Ensure RX cannot disguise a lost radio link by repeating old commands as fresh ones. Verify loss and recovery separately on both links. Confirm local radio-use requirements before transmission.

Two joystick modules provide four analog axes. Proposed mapping uses left vertical for throttle, left horizontal for yaw, right vertical for pitch and right horizontal for roll. Verify spring centering and available buttons. Define an unambiguous arm, disarm, mode and emergency-control mapping before hardware operation. Additional switches may be needed. Do not assume self-centering throttle is safe at startup.

## 5. Hardware inventory and integration gaps

| Component | Quantity or specification | Integration decision |
| --- | --- | --- |
| ESP32 development module | 3 × 30-pin | Verify exact module and pinout separately for TX, RX and FC |
| RA-02 and antennas | 2 modules, 2 × 433 MHz antennas | Custom TX/RX radio integration and testing |
| PS2 analog joysticks | 2 | TX input processing and calibration |
| MPU6500 | 1 | Existing ESP-FC SPI/I2C detection. Prefer SPI when available. Verify axis orientation, sample timing and calibration |
| BMP280 | 1 | Existing barometer driver. Validate pressure noise and propeller airflow effects |
| HMC5883L | 1 | Verify actual chip ID, orientation, calibration and motor-current interference. Check for QMC variants |
| NEO-6M | 1 | Treat as a compatibility gap. Verify legacy UBX or NMEA output using captured data. The inspected ESP-FC navigation path expects newer NAV-PVT messages |
| PWM ESCs | 4 × 30 A | Standard PWM first. Confirm protocol, endpoints and output behavior. Do not assume DShot or RPM telemetry |
| BLDC motors | 4 × A2212/13T 1000 KV | Verify actual motor, propeller, battery and ESC combination under measured load |
| Propellers | 4 × 1045 | Verify fit, rotation, clearance and load |
| Frame and landing stand | F450, one each | Quad X frame. Verify orientation and actual motor order |
| Battery | 3S2P Molicel lithium-ion | Confirm exact cell model, pack limits, protection, wiring and voltage-sensing circuit |
| Buck converter | 1 | Confirm input range, output voltage, continuous current, transient response and grounding |
| Wiring and other weight | 30 g wires plus 50 g other weight | Include both in measured takeoff mass and thrust assessment |

The extra receiver board supersedes the original two-board inventory. The parts list does not establish adequate thrust, safe power delivery or GPIO availability. Produce a per-board resource map covering boot pins, logic levels, buses, interrupts, timers and power before assigning final pins.

## 6. P5 mode and profile catalogue

| Selection | Behavior | Type |
| --- | --- | --- |
| Acro / Rate | Pilot commands angular rates | Base mode |
| Angle | Self-leveling with tilt limits | Base mode |
| Horizon | Blend self-leveling and rate behavior | Base mode |
| Altitude Hold | Maintain height and accept climb/descent commands | Assisted mode |
| Position Hold | Maintain horizontal location and altitude | Assisted mode |
| Heading Hold | Maintain heading when yaw command is neutral | Heading assistance |
| Airmode | Preserve stabilization authority at low throttle | Modifier |
| Beginner | Reduced sensitivity and limited inclination where supported | Profile |
| Sport | More responsive control settings | Profile |

Document the valid combinations, required sensors, entry conditions, pilot override, fallback and visible status for each selection. A rate profile alone cannot enforce an angle limit in Acro. Test engagement, deliberate exit and degraded sensor behavior without sudden command changes.

## 7. P6 telemetry catalogue

| Group | v1 fields |
| --- | --- |
| Battery | Pack voltage, estimated average cell voltage, estimated percentage, low and critical warnings |
| Flight | Roll, pitch, yaw, heading, relative altitude, vertical speed, ground speed, throttle percentage, active mode/profile, arm state, flight duration and motor commands |
| GPS | Latitude, longitude, GPS altitude, satellite count, fix status, ground speed, distance and direction to home, available quality indicators |
| Radio | RSSI, SNR, link quality, packet loss, lost-packet count, measured or estimated latency, receiver connection and failsafe status |
| Sensors | Gyro, accelerometer, magnetic field, pressure, available temperatures, health and calibration status |
| System | CPU use, available RAM, gyro and PID rates, loop duration, jitter, sensor errors, firmware version, uptime and arming-inhibit reasons |

For each field define units, source, validity, timestamp, update rate and destination. Clearly label estimates. Distinguish commanded motor output from measured RPM. Mark missing or stale values unavailable. Define the home reference before computing home-relative fields. A dedicated TX display is outside v1. Provide testable serial output on TX and local FC diagnostics. Use the radio for a prioritized subset and local diagnostics for high-rate data. Document the measured link budget and any unavailable fields.

Battery reporting requires a verified sensing circuit. Pack voltage divided by three estimates average cell voltage and cannot detect an individual weak cell. Defer current, consumed mAh and power until suitable sensing hardware is validated.

## 8. Software and portability requirements

Use C++17 and PlatformIO. Keep existing ESP-FC drivers and hardware abstraction where practical. Separate common algorithms from hardware-specific timing, task creation, GPIO, buses, DMA, storage, USB, wireless and motor signal generation. Support single-core and multicore execution without requiring a second core or a particular operating system. Measure scheduling changes before choosing a core allocation. Avoid blocking I/O, unbounded waits and dynamic allocation in flight-critical paths.

| PlatformIO environment | Reference board ID | Role |
| --- | --- | --- |
| esp32 | lolin32 | First FC development target. Actual 30-pin module pinout still needs confirmation |
| esp32s2 | esp32-s2-saola-1 | Single-core FC |
| esp32s3 | lolin_s3_mini | Dual-core FC |
| esp32c3 | esp32-c3-devkitm-1 | Single-core FC |
| rp2040 | pico | Raspberry Pi Pico FC |
| rp2350 | rpipico2 | Raspberry Pi Pico 2 FC |

Maintain a per-target capability matrix with separate columns for build, bench and flight validation. The six-target requirement applies to FC. TX and RX initially target classic ESP32. Preserve native tests and coverage environments where available.

- Keep common control, mixer mathematics, filtering, sensor fusion, mode logic, failsafe, telemetry definitions and configuration semantics portable.
- Introduce versioned configuration groups, CRC integrity checks, documented defaults, migration tests and safe recovery from corrupt or incompatible settings. Preserve existing settings where possible.
- Target Betaflight Configurator compatibility through MSP and CLI. Verify supported settings by reading, changing, saving and reloading them. Document unsupported features. Do not assume identical PID scaling or tuning across projects.
- For adapted algorithms, document units, coordinate frames, sample intervals, filter state, limits, initialization, mixer feedback and upstream revision. Review licenses and preserve required notices before importing code.

### Suggested repository organization

| Logical location | Responsibility |
| --- | --- |
| firmware/flight-controller/ | ESP-FC-based application, existing libraries, targets and platform abstraction |
| firmware/transmitter/ | Joystick processing, pilot controls, radio and telemetry reception |
| firmware/receiver/ | Radio validation, receiver protocol and telemetry forwarding |
| shared/ | Versioned communication contracts and portable utilities |
| tests/ and simulation/ | Unit, integration, replay, fault-injection and simulation cases |
| hardware/ | Pinouts, power budget, wiring and board resource maps |
| docs/ | Build guide, calibration, interface specifications, decisions and validation records |

Adapt these logical boundaries to the existing tree. Useful starting points in ESP-FC are src/main.cpp and lib/Espfc/src/ with Espfc.cpp, Hardware.cpp, Input.cpp, Control/Controller.cpp, Output/Mixer.cpp, Sensor/GpsSensor.cpp, ModelConfig.hpp, ModelState.hpp and Utils/Storage.cpp. Platform-specific work belongs in the HAL or target layer.

## 9. Mandatory safety and reliability

- Require deliberate arming and disarming, pre-arm sensor and configuration checks, safe initial outputs, motor limits and an independent emergency shutdown command.
- Detect receiver loss, stale or corrupt input, sensor failures, invalid mode combinations, CPU overload, timing failures and watchdog resets. Never automatically re-arm on reconnection or reboot.
- Define and test a fault-response table with trigger, detection time, operator indication, fallback, recovery conditions and test evidence. Distinguish loss of position, altitude, attitude and pilot input. Do not assume automatic landing or return-to-home exists.
- Validate battery warnings and power integrity. Reject invalid settings and report why arming is inhibited.
- Exercise simulated failures first, then controlled propeller-free bench checks. Record untested conditions as open risks. Keep flight acceptance separate from software checks.

## 10. Delivery sequence and release checklist

Each unchecked item represents work to verify, not a completed feature.

- [ ] 01. Record the ESP-FC baseline, native tests and all six target builds.
- [ ] 02. Establish portable interfaces, build automation and regression tests.
- [ ] 03. Verify the actual hardware, resources, power, sensors and motor mapping.
- [ ] 04. Develop independent TX and RX applications and verify the communication contract.
- [ ] 05. Validate command freshness, basic telemetry, arming and fault responses on both links.
- [ ] 06. Demonstrate P1 stability and record timing, vibration and response measurements.
- [ ] 07. Verify P2 Angle behavior and transitions.
- [ ] 08. Verify P3 altitude estimation, hold, pilot override and fallback.
- [ ] 09. Verify GPS compatibility, compass quality and P4 position hold. Evaluate upgrades against recorded drift.
- [ ] 10. Verify P5 selections, combinations, transitions and unavailable-sensor behavior.
- [ ] 11. Verify P6 field coverage, freshness, telemetry priorities and impact on control timing.
- [ ] 12. Run performance, persistence, fault and portability regressions. Update the target matrix.
- [ ] 13. Release v1 only with documented acceptance results, reproducible builds, known limitations and a rollback procedure.
- [ ] 14. Plan future integrations separately.

For every milestone report changed files, reasons, exact build and test commands, results, untested hardware, failures and next steps. Provide an evidence table keyed by requirement, board, firmware revision, test conditions, target, measured result and status. A successful build is not evidence of flight readiness.

## 11. Deferred work

Keep these outside the initial implementation unless explicitly promoted to meet a primary objective.

- Ultrasonic sensor, Arduino Uno auxiliary processing and 20 cm jumper wiring. Verify logic-level compatibility before integration.
- INA219 current, consumed-capacity and power telemetry. Verify shunt, traces, connectors and wiring for actual propulsion current before considering any in-line module.
- Optical flow, LiDAR or time-of-flight rangefinder, and upgraded GNSS are conditional P4 options.
- Return to home, automatic takeoff, automatic landing, waypoint navigation and obstacle avoidance.
- Advanced Blackbox recording, OSD, smartphone app, web configurator, wireless firmware updates and dedicated TX display.
- Advanced ESC telemetry, additional airframes and expansion beyond the six target families.

Retain existing upstream functionality where practical. Basic diagnostic logging remains necessary for v1 verification.

## 12. Open decisions and references

Resolve the following when relevant to the task. Continue independent software work while physical details are pending.

1. Confirm actual ESP32 modules, sensor breakouts, ESC model, available control switches and wiring.
2. Confirm exact Molicel model, pack protection and current limits, buck converter ratings, voltage sensing and complete takeoff mass.
3. Agree on the flight environment and measurable acceptance limits for P1–P6, including position-hold radius, duration, vertical drift and acceptable control latency.
4. Confirm the final mode controls and radio telemetry subset after profiling actual bandwidth.

| Source | Use |
| --- | --- |
| [ESP-FC baseline](https://github.com/rtlopez/esp-fc/tree/04ad10e44ca8c5781683816f1c6fde8be8debe50) | Previously reviewed source, target definitions, sensor drivers and runtime |
| [Owner's Betaflight fork](https://github.com/Deepak7769/betaflight/tree/56eab2f5e0d4edbbc9ce2f068ba3d0d2aa16ca1a) | PID, filters, scheduling, configuration and diagnostic references |
| [INAV](https://github.com/iNavFlight/inav) | Assisted modes and navigation reference |
| [ArduPilot](https://github.com/ArduPilot/ardupilot) | State estimation, altitude and position hold reference |
| [u-blox 6 protocol specification](https://content.u-blox.com/sites/default/files/products/documents/u-blox6_ReceiverDescrProtSpec_%28GPS.G6-SW-10018%29_Public.pdf) | Legacy navigation messages and decoder tests |
| [NEO-6 data sheet](https://content.u-blox.com/sites/default/files/products/documents/NEO-6_DataSheet_%28GPS.G6-HW-09005%29.pdf) | The 2.5 m GPS CEP figure is a statistical specification under test conditions, not a maximum hover error |
| [PX4 optical flow documentation](https://docs.px4.io/main/en/sensor/optical_flow) | Ground-relative velocity and range sensing |

The reviewed commits are reference points. Record the actual workspace revision and verify differences before relying on those paths or capabilities.
