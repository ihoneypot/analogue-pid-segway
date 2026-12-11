# ESP32-C3 Segway controller

Controller for a small two-wheel balancing robot with an L298N dual motor driver and two JGB37-520 brushed gearmotors with quadrature encoders. The firmware runs the digital PID at 200 Hz by default and hosts a phone-friendly controller, tuning panel, oscilloscope and CSV logger on its own Wi-Fi network. Simulation runs without an MPU6050 or motor power.

## Flash and connect

The PlatformIO environment targets the **LOLIN C3 Mini** and pins Arduino ESP32 3.3.8 with ESP-IDF 5.5.4. Wire, WiFi, Preferences and LittleFS come with that Arduino core. The HTTP and WebSocket server and cJSON come with ESP-IDF.

Keep motor power disconnected during initial upload and Wi-Fi checks. Close any serial monitor before uploading, then reopen it and reset the board to capture startup output.

```sh
pio run -e lolin_c3_mini -t upload
pio run -e lolin_c3_mini -t uploadfs
pio device monitor -b 115200
```

1. Join **Segway-ESP32-EA04** in the phone's Wi-Fi settings. This project's LOLIN build sets the SSID in [platformio.ini](platformio.ini). Use the password in [include/board.h](include/board.h). If it changed since the last flash, forget the saved network first.
2. Stay connected if the phone reports that internet access is unavailable.
3. Open **http://192.168.4.1** in the browser. The explicit HTTP scheme selects the ESP32's local web interface.
4. To change the Wi-Fi password, edit `SEGWAY_AP_PASSWORD` or supply it as a quoted build-time definition, then upload the firmware again. Use 8–63 characters.

For a fresh Wi-Fi profile during troubleshooting, override `SEGWAY_AP_SSID` in the build. The boot log shows the active SSID and BSSID and confirms the driver loaded the configured passphrase.

The LOLIN build sets Wi-Fi transmit power to 8.5 dBm for the C3 Mini v1.0. The startup log confirms when the setting is applied. [WEMOS Wi-Fi notes](https://www.wemos.cc/en/latest/c3/c3_mini_1_0_0.html#about-wifi).

| Serial output | Meaning |
| --- | --- |
| `Wi-Fi: Segway-ESP32-EA04 at 192.168.4.1 (WPA2, DHCP running)` | The access point and DHCP server have started. |
| `Wi-Fi: client associated` | The ESP32 saw the device associate. |
| `Wi-Fi: DHCP assigned 192.168.4.x` | The phone obtained a local IP. |
| `Wi-Fi: client disconnected (reason …)` | The numeric Wi-Fi reason helps distinguish handshake failures from client disconnects. |
| `LittleFS missing` or an HTTP 503 | Upload the web image with `uploadfs`. |

To check the browser with no motor power, select **System → Simulation**, apply, and switch to **Oscilloscope**. The default sine input exercises the simulation PID while disarmed. Use **Pendulum plant** and arm the simulated driver to close the virtual loop.

## Bring-up

- [L298N, JGB37-520 and encoder wiring](docs/wiring.md)
- [Encoder and IMU calibration, PID tuning and safety checks](docs/bringup.md)
- [Firmware architecture and backend integration](docs/architecture.md)
- [WebSocket and CSV formats](docs/protocol.md)

Upload firmware and LittleFS independently. **Save to ESP32** stores the current configuration in NVS. **Load from ESP32** restores it. Save after changing settings or calibration if you want them to persist across reboot. **Restore defaults** applies the factory configuration in RAM.

Upload both images for a dashboard update. The firmware checks the LittleFS dashboard version and reports an upload instruction when the files are missing or mismatched. **Enable manual driving** is above the joystick in **Drive** and becomes available after balance starts.

Create release work branches from `develop` and commit each released firmware version with its matching dashboard. When dashboard assets change, update the marker in `include/board.h` and `data/dashboard-version.txt` and the asset URLs in `data/index.html` in the same commit.

The controller can calibrate and balance at startup with the phone disconnected. The default activation window is **±3° from neutral for 500 ms**. Adjust both settings in **System**. **Automatic self-balancing** in **Drive** controls activation from standby. After balance starts, **Enable manual driving** unlocks the joystick for that browser. Follow the powered bench checks before enabling motor power. An IMU-only build can hold a tuned inclination and may still drift along the floor.

Fresh settings and upgrades start with automatic activation off. The JGB37-520 upgrade retains IMU calibration, PID settings and the saved motion limits. It resets minimum motor duty so you can measure the new motors' starting duty. After the powered bench checks, enable **Automatic self-balancing** in **Drive** and use **Save to ESP32** while disarmed.

The host-side smoke check covers PID limits, simulated input, startup and fault transitions, neutral correction, drive timeouts, ramps and steering priority.

```sh
c++ -std=c++17 -Iinclude test/smoke.cpp src/controllers.cpp src/balance.cpp -o /tmp/segway-smoke
/tmp/segway-smoke
```

### Autonomous balancing and manual driving

| Files | Change |
| --- | --- |
| `include/application.h`, `src/application.cpp`, `include/balance.h`, `src/balance.cpp` | Upright confirmation, manual-drive ownership and heartbeat, recovery and fault rearm |
| `include/hardware.h`, `src/hardware.cpp` | Gravity check during activation and stationary neutral-angle capture |
| `include/settings.h`, `src/storage.cpp` | Configurable activation and recovery limits, storage migration |
| `include/telemetry.h`, `src/web.cpp`, `data/index.html`, `data/app.js` | Manual-drive and rearm controls, status, and WebSocket commands |
| `test/smoke.cpp`, `README.md`, `docs/architecture.md`, `docs/bringup.md`, `docs/protocol.md` | Host checks, commissioning sequence and protocol updates |

Verified the LOLIN firmware build, host smoke checks, L298N GPIO and enable sequencing with stub hardware, and the previous driver's settings upgrade with mock NVS. A host run of the application control loop with stub hardware exercised tilted startup, gravity confirmation, correction beyond the activation window, manual-drive entry and exit, disconnect, timeout, recovery, fall and sensor fault. Physical validation remains for the L298N wiring, rotation direction, restoring response and shutdown. [Powered bench procedure](docs/bringup.md).
