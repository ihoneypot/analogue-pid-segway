# ESP32 Segway controller

Controller for a small two-wheel balancing robot with an L298N dual motor driver and two JGB37-520 brushed gearmotors with quadrature encoders. The firmware runs the digital PID at 200 Hz by default and hosts a phone-friendly controller, tuning panel, oscilloscope and CSV logger on its own Wi-Fi network. Simulation runs without an MPU6050 or motor power.

## Flash and connect

The default PlatformIO target is the dual-core **DOIT ESP32 DevKit V1** (`esp32doit-devkit-v1`) with Arduino at 115200 baud. Select `lolin_c3_mini` to build for the C3 wiring. The current build uses Arduino ESP32 3.3.8 with ESP-IDF 5.5.4. Wire, WiFi, Preferences and LittleFS come with Arduino. The HTTP server, GPTimer and cJSON come with ESP-IDF.

Keep motor power disconnected during initial upload and Wi-Fi checks. Close any serial monitor before uploading, then reopen it and reset the board to capture startup output.

```sh
pio run -e esp32doit-devkit-v1 -t upload
pio run -e esp32doit-devkit-v1 -t uploadfs
pio device monitor -b 115200
```

1. Join **Segway-ESP32-EA04** in the phone's Wi-Fi settings. If both controllers are available, power one at a time so the phone joins the intended board. The SSID is configured in [platformio.ini](platformio.ini) and the password in [include/board.h](include/board.h). If the password changed since the last flash, forget the saved network first.
2. Stay connected if the phone reports that internet access is unavailable.
3. Open **http://192.168.4.1** in the browser. The explicit HTTP scheme selects the ESP32's local web interface.
4. To change the Wi-Fi password, edit `SEGWAY_AP_PASSWORD` or supply it as a quoted build-time definition, then upload the firmware again. Use 8–63 characters.

For a fresh Wi-Fi profile during troubleshooting, override `SEGWAY_AP_SSID` in the build. The boot log shows the active SSID and BSSID and confirms the driver loaded the configured passphrase.

The LOLIN build sets Wi-Fi transmit power to 8.5 dBm for the C3 Mini v1.0. The startup log confirms when the setting is applied. [WEMOS Wi-Fi notes](https://www.wemos.cc/en/latest/c3/c3_mini_1_0_0.html#about-wifi).

On the DevKit V1, Wi-Fi, network polling and the HTTP/WebSocket server run on core 0. The balance task, its hardware timer interrupt, MPU6050 and wheel encoder handling run on core 1. The USB startup log reports both core assignments.

| Serial output | Meaning |
| --- | --- |
| `Wi-Fi: Segway-ESP32-EA04 at 192.168.4.1 (WPA2, DHCP running)` | The access point and DHCP server have started. |
| `Wi-Fi: client associated` | The ESP32 saw the device associate. |
| `Wi-Fi: DHCP assigned 192.168.4.x` | The phone obtained a local IP. |
| `Wi-Fi: client disconnected (reason …)` | The numeric Wi-Fi reason helps distinguish handshake failures from client disconnects. |
| `LittleFS missing` or an HTTP 503 | Upload the web image with `uploadfs`. |

To check the browser with no motor power, select **System → Simulation**, apply, and switch to **Oscilloscope**. The default sine input exercises the simulation PID while disarmed. Use **Pendulum plant** and arm the simulated driver to close the virtual loop.

## Wheel feedback

Firmware 0.1.32 keeps LittleFS dashboard 21. The fall cutoff applies to forward/backward tilt only. The controller still checks sideways inclination before arming and displays it while running.

**System → Motor driver** exposes the L298N motor compensation ramp (15 ms) and a digital PID boost for worsening tilt (up to 15% of the proportional term by default). Both settings were introduced in 0.1.31. Set them to 60 ms and 0% to reproduce the 0.1.30 response.

The complementary filter reduces accelerometer influence during motion. Existing encoder settings continue to provide measurements. Speed regulation and stationary position hold are separate opt-in controls in **System**. Follow the [commissioning sequence](docs/bringup.md#commissioning-the-balance-changes) to enable them in order.

## Bring-up

- [L298N, JGB37-520 and encoder wiring](docs/wiring.md)
- [Encoder and IMU calibration, PID tuning and safety checks](docs/bringup.md)
- [Firmware architecture and backend integration](docs/architecture.md)
- [WebSocket and CSV formats](docs/protocol.md)

Upload firmware and LittleFS independently. **Save to ESP32** stores the current configuration in NVS. **Load from ESP32** restores it. Save after changing settings or calibration if you want them to persist across reboot. **Restore defaults** applies the factory configuration in RAM.

Each board has its own NVS. Use **Download JSON** on the old controller to reference its PID gains, motor and encoder inversion settings and wheel geometry. Recalibrate the IMU and check both motor directions on the DevKit before enabling automatic balancing.

Upload both images for a dashboard update. The firmware checks the LittleFS dashboard version and reports an upload instruction when the files are missing or mismatched. **Enable manual driving** is above the joystick in **Drive** and becomes available after balance starts.

Create release work branches from `develop` and commit each released firmware version with its matching dashboard. When dashboard assets change, update the marker in `include/board.h` and `data/dashboard-version.txt` and the asset URLs in `data/index.html` in the same commit.

The controller can calibrate and balance at startup with the phone disconnected. The default activation window is **±3° from neutral for 500 ms**. Adjust both settings in **System**. **Automatic self-balancing** in **Drive** controls activation from standby. After balance starts, **Enable manual driving** unlocks the joystick for that browser. Follow the powered bench checks before enabling motor power. An IMU-only build can hold a tuned inclination and may still drift along the floor.

Fresh settings start with automatic activation off. Upgrading from 0.1.26 retains the stored automatic activation setting, motor duty limits, IMU calibration, PID settings and encoder geometry. Older settings from before the JGB37-520 upgrade reset minimum motor duty and automatic activation. After the powered bench checks, enable **Automatic self-balancing** in **Drive** and use **Save to ESP32** while disarmed.

The host-side smoke check covers sensor fusion, speed feedback, position hold, motor compensation, PID limits, simulated input, startup and fault transitions, neutral correction, drive timeouts, ramps and steering priority.

```sh
c++ -std=c++17 -Iinclude test/smoke.cpp src/controllers.cpp src/balance.cpp src/fusion.cpp -o /tmp/segway-smoke
/tmp/segway-smoke
```

### Autonomous balancing and manual driving

| Files | Change |
| --- | --- |
| `include/application.h`, `src/application.cpp`, `include/balance.h`, `src/balance.cpp` | Upright confirmation, manual-drive ownership and heartbeat, recovery and fault rearm |
| `include/hardware.h`, `src/hardware.cpp`, `src/fusion.cpp` | Gravity check during activation and stationary neutral-angle capture |
| `include/settings.h`, `src/storage.cpp` | Configurable activation and recovery limits, storage migration |
| `include/telemetry.h`, `src/web.cpp`, `data/index.html`, `data/app.js` | Manual-drive and rearm controls, status, and WebSocket commands |
| `test/smoke.cpp`, `README.md`, `docs/architecture.md`, `docs/bringup.md`, `docs/protocol.md` | Host checks, commissioning sequence and protocol updates |

Verified the LOLIN firmware build, host smoke checks, L298N GPIO and enable sequencing with stub hardware, and the previous driver's settings upgrade with mock NVS. A host run of the application control loop with stub hardware exercised tilted startup, gravity confirmation, correction beyond the activation window, manual-drive entry and exit, disconnect, timeout, recovery, fall and sensor fault. Physical validation remains for the L298N wiring, rotation direction, restoring response and shutdown. [Powered bench procedure](docs/bringup.md).
