# F450 Webots lab

Start_F450.cmd selects the virtual endpoint. The Webots controller opens a companion window using the same Python interpreter with Tkinter. Closing the window does not stop Webots. The sensor tab shows Webots inputs sampled after validated exchanges, at most ten times per wall-clock second. Age uses host monotonic time. A gap of 750 ms marks the display stale, independent of the firmware watchdog.

Virtual mode mirrors throttle to all motors. It runs no aircraft PID. The disconnected PID tab and Start_PID_Tuning.cmd use a unitless three-sample exercise. Apply & Restart saves ~/.f450-webots/offline.json and restarts that exercise only. This file never configures Webots motors or a board. The previous board-writing panel is retired. FirmwareEndpoint refuses inherited F450_PID_PROFILE before opening serial.

Existing monitor and HITL modes require separate explicit selection. Their dashboard is observational only. A validated reply establishes packet exchange, not board identity or active gains. No firmware PID readback is attempted. Check the Webots console for startup or timeout failures. No firmware, hardware or flight validation follows from passing offline tests.

From controllers/f450_hitl run python -m unittest discover -v after installing the simulator requirements. Tests use synthetic packets and mocked serial construction.
