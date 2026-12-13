# Firmware and backend integration

```mermaid
flowchart LR
    IMU["MPU6050 acquisition"] --> F["Sensor fusion"]
    F --> B["Balance controller"]
    E["Wheel encoders"] --> V["Optional speed feedback"]
    V -->|"Bounded lean target"| B
    SIM["Simulation signal or plant"] --> B
    B <-->|"Degrees, degrees/s, normalised output"| PID["IPIDController"]
    B -->|"Signed left and right commands"| M["IMotorDriver"]
    SAFE["Safety supervisor"] --> B
    B --> T["Latest telemetry snapshot"]
    W["HTTP and WebSocket task"] <--> T
    W <--> N["NVS configuration"]
```

The hardware GPTimer alarm wakes a high-priority control task. Its frame reads the IMU with a bounded bus timeout, estimates tilt, evaluates the safety state, updates the selected PID and drives the selected motor backend. Timing, fault and validity fields travel in the same snapshot as the signals. HTTP consumes the latest snapshot and skips missed telemetry slots. NVS writes use a disarmed maintenance state.

On the DOIT ESP32 DevKit V1, control initialization and the balance task run on core 1. The timer and encoder interrupts are allocated from that core. The network poller, Wi-Fi event task, TCP/IP and HTTP/WebSocket server run on core 0. The control task exchanges requests, joystick input and telemetry snapshots with the web server under a FreeRTOS spinlock. A worker on the network core streams LittleFS assets in 1 KiB chunks over reusable HTTP connections. The HTTP task handles WebSocket writes without waiting for TCP space. Each session retains its own partial frame and offset. The network poller also performs disarmed NVS saves. On the single-core C3, all application tasks use core 0.

`Application` injects PID and motor implementations. `BalanceController` uses the common interfaces in `interfaces.h`. Settings validate against both value ranges and cross-field constraints. Controller switches require disabled outputs and preserve distinct PID profiles.

## Pitch estimation

When disarmed the complementary filter uses the configured time constant and valid gravity readings for alignment. While armed the gyro predicts pitch. The filter reduces accelerometer influence as the pitch disagreement, angular rate or departure from 1 g grows. The correction is capped at 4°/s, independently of gyro motion. The existing lateral tilt and upright checks still use the gravity measurements directly. In Diagnostics and CSV, `AccelNorm` is the magnitude after bias correction and `AccelWeight` is the fraction of the normal accelerometer correction applied. Check the norm with the chassis stationary. Use level calibration for a sensor aligned with the chassis before setting upright zero.

## Autonomous operation

`Application` starts the control task before networking. Boot gyro calibration averages two seconds of stationary data and preserves stored accelerometer offsets, mechanical zero and neutral angle. `BalanceMode` enters **WAITING_UPRIGHT** with motor outputs and PID integration disabled. Filtered and gravity-derived pitch must both remain within the activation window around neutral, sideways inclination must be within the same window around level, and pitch rate must stay below 5°/s. The window defaults to ±3° and the configurable confirmation time defaults to 500 ms. Leaving the window resets confirmation. Both automatic and manual activation of the physical controller use this gate and begin correction toward the stored neutral angle on the first active frame.

The automatic setting controls activation from standby. Explicit disarm blocks automatic activation until the setting is explicitly enabled again or the controller is restarted. **FALLEN**, **FAULT** and **EMERGENCY_STOP** latch the shutdown reason, disable the motors and reset the PID. After the condition clears, **Rearm controller** returns to standby and starts a fresh upright confirmation. A watchdog, panic or brownout reset also requires manual rearming.

Autonomous **BALANCING** holds neutral with the joystick locked. **Enable manual driving** grants **DRIVING** mode to one browser, whose heartbeat carries the current joystick position. Positive logical wheel commands represent chassis-forward motion. With speed feedback disabled, the forward joystick target uses the balance polarity to select the measured pitch direction for forward lean. Centering the joystick keeps manual mode active and ramps the lean target toward neutral. Disable, disconnect, heartbeat timeout or reaching the recovery angle returns to **BALANCING**. The controller cancels steering and ramps out the lean offset while preserving PID state. Between the recovery and fall angles it continues correcting pitch. The fall limit applies only to pitch. Sideways inclination remains available for telemetry and the pre-arm check. The mixer applies balancing first and limits steering to the remaining actuator range. The PID's effective correction limit accounts for motor duty and compensation.

In autonomous digital balance, the controller increases the P term when the pitch rate points away from both the ramped neutral angle and the active setpoint. It scales the configured percentage linearly from zero to full effect across 0–0.5° of displacement from neutral and 2–10°/s of outward pitch rate, multiplying the two weights. The signed addition is limited to ±0.05 of normalized command before integral anti-windup and PID saturation. It drops to zero during return motion or manual driving. Analogue and simulated PID operation are unchanged.

The inner loop takes its requested lean angle from the motion layer. Each JGB37-520 quadrature encoder is decoded on both edges of A and B using GPIO interrupts. The control task snapshots counts and computes speed over roughly 50 ms. After calibration, telemetry reports speed for each wheel, their mean speed and mean signed wheel travel from encoder activation. It assumes equal wheel diameters. Optional speed control shortens the speed window to 20 ms, filters the mean with a 50 ms time constant and samples it before PID evaluation. The joystick requests signed speed. The speed error times the gain and forward pitch sign produces a lean request, bounded by the speed correction limit and the existing driving inclination and slew limits. With zero speed requested, forward motion requests backward lean. Missing speed or reaching the recovery angle returns the target to neutral. Disarming clears feedback. Simulation retains direct lean control.

With position hold selected, the outer loop captures mean wheel position once the joystick is centered and filtered speed stays below 0.03 m/s for 150 ms. It converts displacement beyond 3 mm to a signed speed target capped by both speed limits. Joystick motion, steering, displacement beyond 20 cm, recovery, loss of a usable measurement or disarming clears the reference. Position is relative wheel travel, so slip will affect accuracy.

## Digital PID

Inclination is in degrees, angular velocity in degrees/s, and elapsed time in seconds. The controller records the setpoint `r`, angle `y`, and error `e = r - y`. Inside the deadband it uses zero error for P and I.

- `P = Kp × e`.
- `I_candidate = clamp(I + Ki × e × dt, -I_limit, I_limit)`. Integration is held when that change drives a saturated output farther into saturation.
- `D = Kd × filtered_derivative`. The derivative is either negative angular velocity or the change in error divided by actual elapsed time. The first-order filter moves toward that derivative with weight `1 − exp(−2π × cutoff_hz × dt)`. A cutoff of zero bypasses the filter.
- `u = clamp(P + I + D, -u_limit, u_limit)`. When an enabled integral branch has headroom, tuning changes back-calculate I to reduce output steps.

The mixer limits differential steering to the remaining normalised command range. Motor compensation, direction and duty mapping belong to the driver.

## External analogue PID

1. Implement `IDAC`, `IADC` and `IDigitalPot` from `interfaces.h` in hardware-specific modules once the parts and buses are known. Enforce bounded transfers and calibrated voltage limits. Choose a DAC and ADC after budgeting settling time, conversion latency, update rate and resolution.
2. Build `AnalogConfig` in `controllers.h` from measured converter ranges. Choose `SeparateAngles` for an external error amplifier or `Error` for a single MCU-generated error. Set zero, offset, gain and inversion in each `VoltageMap`. Scale and protect bipolar signals externally before they reach low-voltage inputs.
3. Implement `IAnalogCircuit` for the actual resistor, capacitor and pot network. Convert desired gains to wipers with a calibrated curve or a table. Model leaky integration, derivative RC filtering, summing gain and output offset using the actual topology. Use switches or reset hardware where needed and report only implemented capability bits. Confirm pot terminal voltage and wiper current against the component specifications.
4. Configure ADC taps A–K with measured ranges. The backend updates optional channels round-robin and reports invalid samples as missing. Map measured contributions to the common P/I/D terms only when scaling and provenance are known. DAC telemetry reports the commanded voltage. Show circuit-specific component edits in the expandable browser panel once the circuit schema and two-way calibration are defined.
5. In `main.cpp`, inject the converters, circuit and calibration into `AnalogPIDController` and set analogue availability. Verify neutral input and output range during initialization before arming. Validate ADC/DAC phase and latency at the actual control rate. The analogue circuit remains continuous between firmware samples.

For comparison, supply the same timestamped `PIDInput` to a second controller instance after the active update. Give it an independent configuration and publish its samples and timing alongside the active result. Keep steering and `IMotorDriver::setOutputs` attached to the active result only. Start with step and sine inputs in a disarmed experiment, and align data by measured acquisition and conversion delay before calculating gains or settling time. Shadow comparison and component-level editing are future hardware work.

## L298N H-bridge

The physical backend in `main.cpp` is `L298NMotorDriver`. Each motor uses a GPIO enable and two PWM-capable direction inputs. The selected input carries PWM while the other stays low, so the off portion of each pulse selects brake. The backend drops enable and waits 10 µs before changing direction. At zero command or shutdown it drops enable to select coast. When minimum duty is configured, PWM starts above a small demand threshold. A lower threshold releases the drive in its current direction. For demands below the configured minimum, the extra breakaway duty increases with demand or time held in the same direction, reaching its full value by the configured compensation time (15 ms by default). Stopping or reversing restarts this ramp. A nominal demand at or above the configured minimum receives the full compensation immediately. The boost tapers to zero at twice the minimum or the channel ceiling, whichever is lower. `healthy()` reports GPIO and PWM failures that the firmware can detect. Motor current and driver faults are unavailable through the module's control pins.

For a custom board, implement `IMotorDriver` for its gate driver, PWM and feedback interfaces. Replace the physical driver instance passed by `main.cpp` and keep `SimulatedMotorDriver` for software operation. Implement safe startup and disable states, define coast and brake behavior, and report hardware faults through `healthy()` and capabilities. Keep shoot-through prevention, dead time and overcurrent protection in the hardware or gate driver. Sample current, temperature and battery condition at appropriate rates. Expose additional telemetry through the existing schema and add controls only when the backend reports support.
