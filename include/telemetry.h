#pragma once
#include "interfaces.h"

#define SEGWAY_SIGNALS(X) \
    X(Ax, "Accel X", "g", "IMU", Measured) \
    X(Ay, "Accel Y", "g", "IMU", Measured) \
    X(Az, "Accel Z", "g", "IMU", Measured) \
    X(Gx, "Gyro X", "°/s", "IMU", Measured) \
    X(Gy, "Gyro Y", "°/s", "IMU", Measured) \
    X(Gz, "Gyro Z", "°/s", "IMU", Measured) \
    X(AccelAngle, "Accelerometer angle", "°", "IMU", Calculated) \
    X(GyroAngle, "Integrated gyro angle", "°", "IMU", Estimated) \
    X(Angle, "Filtered inclination", "°", "IMU", Estimated) \
    X(Rate, "Angular velocity", "°/s", "IMU", Calculated) \
    X(Setpoint, "Setpoint", "°", "PID inputs", Calculated) \
    X(MeasuredAngle, "PID input angle", "°", "PID inputs", Estimated) \
    X(Error, "PID error", "°", "PID inputs", Calculated) \
    X(P, "P contribution", "1", "PID internals", Calculated) \
    X(I, "I contribution", "1", "PID internals", Calculated) \
    X(D, "D contribution", "1", "PID internals", Calculated) \
    X(Integral, "Integral accumulator", "1", "PID internals", Calculated) \
    X(Derivative, "Filtered derivative", "°/s", "PID internals", Calculated) \
    X(Raw, "Unlimited output", "1", "PID internals", Calculated) \
    X(Output, "Limited output", "1", "PID internals", Calculated) \
    X(Saturated, "Saturated", "bool", "PID internals", Calculated) \
    X(Dac0, "DAC 1 command", "V", "Analogue PID", Calculated) \
    X(Dac1, "DAC 2 command", "V", "Analogue PID", Calculated) \
    X(Adc, "Output ADC", "V", "Analogue PID", Measured) \
    X(WiperP, "P wiper", "step", "Analogue PID", Calculated) \
    X(WiperI, "I wiper", "step", "Analogue PID", Calculated) \
    X(WiperD, "D wiper", "step", "Analogue PID", Calculated) \
    X(TapA, "A · Error amplifier", "V", "Analogue PID", Measured) \
    X(TapB, "B · Proportional amplifier", "V", "Analogue PID", Measured) \
    X(TapC, "C · Integral amplifier", "V", "Analogue PID", Measured) \
    X(TapD, "D · Derivative amplifier", "V", "Analogue PID", Measured) \
    X(TapE, "E · Adjusted P", "V", "Analogue PID", Measured) \
    X(TapF, "F · Adjusted I", "V", "Analogue PID", Measured) \
    X(TapG, "G · Adjusted D", "V", "Analogue PID", Measured) \
    X(TapH, "H · Derivative filter", "V", "Analogue PID", Measured) \
    X(TapI, "I · DC offset", "V", "Analogue PID", Measured) \
    X(TapJ, "J · Summing amplifier", "V", "Analogue PID", Measured) \
    X(TapK, "K · Non-inverted output", "V", "Analogue PID", Measured) \
    X(AnalogNorm, "Normalised analogue output", "1", "Analogue PID", Calculated) \
    X(Left, "Left command", "1", "Motors", Calculated) \
    X(Right, "Right command", "1", "Motors", Calculated) \
    X(LeftPwm, "Left PWM duty", "1", "Motors", Calculated) \
    X(RightPwm, "Right PWM duty", "1", "Motors", Calculated) \
    X(LeftDir, "Left direction", "±1", "Motors", Calculated) \
    X(RightDir, "Right direction", "±1", "Motors", Calculated) \
    X(LeftCurrent, "Left current", "A", "Motors", Measured) \
    X(RightCurrent, "Right current", "A", "Motors", Measured) \
    X(Forward, "Forward command", "1", "Motors", Calculated) \
    X(Steering, "Steering command", "1", "Motors", Calculated) \
    X(LoopUs, "Control execution", "µs", "System", Measured) \
    X(LoopHz, "Control frequency", "Hz", "System", Measured) \
    X(Jitter, "Control timing error", "µs", "System", Calculated) \
    X(Deadlines, "Missed control deadlines", "count", "System", Calculated) \
    X(ImuUs, "IMU transfer", "µs", "System", Measured) \
    X(TelemetryHz, "Telemetry frequency", "Hz", "System", Measured) \
    X(Dropped, "Dropped telemetry slots", "count", "System", Calculated) \
    X(Battery, "Battery voltage", "V", "System", Measured) \
    X(PidUs, "PID execution", "µs", "System", Measured) \
    X(NeutralAngle, "Neutral balancing angle", "°", "PID inputs", Calculated) \
    X(DriveOffset, "Driving setpoint offset", "°", "PID inputs", Calculated) \
    X(BalanceCorrection, "Balancing motor correction", "1", "Motors", Calculated) \
    X(SteeringCorrection, "Steering motor correction", "1", "Motors", Calculated) \
    X(WheelSpeed, "Mean wheel speed", "m/s", "Motion feedback", Calculated) \
    X(WheelPosition, "Mean wheel displacement", "m", "Motion feedback", Calculated) \
    X(SideTilt, "Sideways inclination", "°", "IMU", Calculated) \
    X(LeftEncoderCount, "Left encoder count", "count", "Motion feedback", Measured) \
    X(RightEncoderCount, "Right encoder count", "count", "Motion feedback", Measured) \
    X(LeftWheelSpeed, "Left wheel speed", "m/s", "Motion feedback", Calculated) \
    X(RightWheelSpeed, "Right wheel speed", "m/s", "Motion feedback", Calculated) \
    X(LeftEncoderRejected, "Left rejected encoder edges", "count", "Motion feedback", Calculated) \
    X(RightEncoderRejected, "Right rejected encoder edges", "count", "Motion feedback", Calculated) \
    X(WifiDisconnects, "Wi-Fi station disconnects", "count", "System", Calculated) \
    X(WifiDisconnectReason, "Last Wi-Fi disconnect reason", "code", "System", Measured) \
    X(WebSocketSendFailures, "WebSocket send failures", "count", "System", Calculated) \
    X(WebSocketBusySkips, "Samples skipped for busy sockets", "count", "System", Calculated) \
    X(WifiClientRssi, "Weakest Wi-Fi client signal", "dBm", "System", Measured) \
    X(WebSocketPendingSkips, "Skips with output queued", "count", "System", Calculated) \
    X(WebSocketAckSkips, "Skips waiting for telemetry ACK", "count", "System", Calculated) \
    X(WebSocketBlockedSkips, "Skips with socket not writable", "count", "System", Calculated) \
    X(AccelNorm, "Corrected acceleration magnitude", "g", "IMU", Calculated) \
    X(AccelWeight, "Accelerometer correction weight", "1", "IMU", Calculated) \
    X(TargetSpeed, "Speed target", "m/s", "Motion feedback", Calculated) \
    X(FilteredSpeed, "Filtered wheel speed", "m/s", "Motion feedback", Estimated) \
    X(SpeedLean, "Requested speed correction", "°", "Motion feedback", Calculated) \
    X(HoldError, "Position hold error", "m", "Motion feedback", Calculated) \
    X(WheelAcceleration, "Mean wheel acceleration", "m/s²", "Motion feedback", Estimated) \
    X(CorrectionLimit, "Effective correction limit", "1", "Motors", Calculated) \
    X(FallBoost, "Extra P during a fall", "1", "PID internals", Calculated)

enum Signal : size_t {
#define SIGNAL_ENUM(id, label, unit, group, source) id,
    SEGWAY_SIGNALS(SIGNAL_ENUM)
#undef SIGNAL_ENUM
    SignalCount
};
struct SignalInfo { const char* key; const char* label; const char* unit; const char* group; Source source; };
constexpr SignalInfo signals[]{
#define SIGNAL_INFO(id, label, unit, group, source) {#id, label, unit, group, Source::source},
    SEGWAY_SIGNALS(SIGNAL_INFO)
#undef SIGNAL_INFO
};
#undef SEGWAY_SIGNALS

enum class Fault : uint8_t { None, EmergencyStop, Imu, Fall, PID, Motor, Timing, Battery, SideFall, Recovery };
enum class OperatingState : uint8_t {
    Initialising, Calibrating, WaitingUpright, Balancing, Driving, Fallen, Fault, EmergencyStop
};

struct Telemetry {
    uint64_t timestampUs = 0;
    uint32_t revision = 1, owner = 0;
    bool armed = false, neutral = true, calibrating = false, maintenance = false, valid = false;
    bool autoPending = false, canArm = false, canRearm = false, canDrive = false;
    OperatingState state = OperatingState::Initialising;
    Fault fault = Fault::None;
    const char* calibrationMessage = "";
    const char* armHint = "";
    Source pidTerms = Source::Unavailable;
    std::array<float, SignalCount> values;

    Telemetry() { values.fill(NAN); }
    float& operator[](Signal s) { return values[s]; }
    float operator[](Signal s) const { return values[s]; }
};
