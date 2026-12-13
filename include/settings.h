#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

enum class ControllerKind : uint8_t { Digital, Analog, Simulation };
enum class Waveform : uint8_t { Sine, Square, Triangle, Step, Plant };

struct PIDConfig {
    float kp = .035f, ki = 0, kd = .002f;
    float integralLimit = .25f, outputLimit = .55f;
    float derivativeHz = 20, deadband = 0;
    bool p = true, i = true, d = true, derivativeOnMeasurement = true;
};

struct ImuConfig {
    int tiltAxis = 0, upAxis = 2, gyroAxis = 1;
    int tiltSign = 1, upSign = 1, gyroSign = -1;
    float gyroBias[3]{}, accelBias[3]{};
    float filterSeconds = .15f, zeroAngle = 0;
};

struct MotorChannelConfig {
    float compensation = 1, minimum = 0, maximum = .65f;
    bool invert = false;
};
struct MotorConfig {
    MotorChannelConfig left{}, right{1, 0, .65f, true};
    int frequency = 4000;
};
struct MotionConfig {
    float trim = 0, driveAngle = 4, steering = .2f;
    float setpointSlew = 30;
    int balanceSign = 1;
    float returnSlew = 30;
};
struct SafetyConfig {
    float armAngle = 3, fallAngle = 12;
    int commandTimeoutMs = 400, watchdogPeriods = 4;
    float lowBatteryV = 0;
    bool autoBalance = false;
    int armConfirmMs = 500;
    float recoveryAngle = 10;
};
struct SimulationConfig {
    Waveform waveform = Waveform::Sine;
    float amplitude = 5, frequency = .5f, offset = 0, noise = 0, disturbance = 5;
};
struct EncoderConfig {
    bool enabled = false, invertLeft = false, invertRight = false;
    int leftCountsPerRev = 0, rightCountsPerRev = 0;
    float wheelDiameterMm = 0;
};
struct SpeedConfig {
    bool enabled = false;
    int forwardPitchSign = 1;
    float gain = 4, maxSpeed = .25f, maxLean = 1.5f;
};
struct HoldConfig {
    bool enabled = false;
    float gain = 1, maxSpeed = .05f;
};
constexpr int defaultMotorRampMs = 15;
struct Settings {
    ControllerKind controller = ControllerKind::Digital;
    int controlHz = 200, telemetryHz = 25;
    PIDConfig digital{}, analog{}, simulated{};
    ImuConfig imu{};
    MotorConfig motor{};
    MotionConfig motion{};
    SafetyConfig safety{};
    SimulationConfig simulation{};
    EncoderConfig encoders{};
    SpeedConfig speed{};
    HoldConfig hold{};
    // Keep new fields at the end so earlier saved records remain readable.
    int motorRampMs = defaultMotorRampMs;
    int fallBoostPct = 15;

    PIDConfig& pid() {
        if (controller == ControllerKind::Analog) return analog;
        return controller == ControllerKind::Simulation ? simulated : digital;
    }
    const PIDConfig& pid() const {
        if (controller == ControllerKind::Analog) return analog;
        return controller == ControllerKind::Simulation ? simulated : digital;
    }
};

// One field list drives range checks and the wire representation.
template<class P, class Visit>
void pidFields(P& p, Visit f) {
    f("kp", p.kp, 0, 5);
    f("ki", p.ki, 0, 5);
    f("kd", p.kd, 0, 5);
    f("integralLimit", p.integralLimit, 0, 1);
    f("outputLimit", p.outputLimit, .01, 1);
    f("derivativeHz", p.derivativeHz, 0, 100);
    f("deadband", p.deadband, 0, 5);
    f("p", p.p, 0, 1);
    f("i", p.i, 0, 1);
    f("d", p.d, 0, 1);
    f("derivativeOnMeasurement", p.derivativeOnMeasurement, 0, 1);
}

template<class S, class Visit>
void settingFields(S& s, Visit f) {
    f("controller", s.controller, 0, 2);
    f("controlHz", s.controlHz, 50, 500);
    f("telemetryHz", s.telemetryHz, 5, 50);
    f("trim", s.motion.trim, -8, 8);
    f("driveAngle", s.motion.driveAngle, 0, 10);
    f("steering", s.motion.steering, 0, .5);
    f("setpointSlew", s.motion.setpointSlew, 1, 120);
    f("returnSlew", s.motion.returnSlew, 1, 120);
    f("balanceSign", s.motion.balanceSign, -1, 1);
    f("tiltAxis", s.imu.tiltAxis, 0, 2);
    f("upAxis", s.imu.upAxis, 0, 2);
    f("gyroAxis", s.imu.gyroAxis, 0, 2);
    f("tiltSign", s.imu.tiltSign, -1, 1);
    f("upSign", s.imu.upSign, -1, 1);
    f("gyroSign", s.imu.gyroSign, -1, 1);
    f("filterSeconds", s.imu.filterSeconds, .01, 2);
    f("zeroAngle", s.imu.zeroAngle, -180, 180);
    f("gyroBiasX", s.imu.gyroBias[0], -40, 40);
    f("gyroBiasY", s.imu.gyroBias[1], -40, 40);
    f("gyroBiasZ", s.imu.gyroBias[2], -40, 40);
    f("accelBiasX", s.imu.accelBias[0], -.5, .5);
    f("accelBiasY", s.imu.accelBias[1], -.5, .5);
    f("accelBiasZ", s.imu.accelBias[2], -.5, .5);
    f("pwmHz", s.motor.frequency, 500, 12000);
    f("motorRampMs", s.motorRampMs, 1, 120);
    f("fallBoostPct", s.fallBoostPct, 0, 25);
    f("leftComp", s.motor.left.compensation, .25, 2);
    f("rightComp", s.motor.right.compensation, .25, 2);
    f("leftMin", s.motor.left.minimum, 0, .5);
    f("rightMin", s.motor.right.minimum, 0, .5);
    f("leftMax", s.motor.left.maximum, .05, 1);
    f("rightMax", s.motor.right.maximum, .05, 1);
    f("leftInvert", s.motor.left.invert, 0, 1);
    f("rightInvert", s.motor.right.invert, 0, 1);
    f("encoderEnabled", s.encoders.enabled, 0, 1);
    f("encoderInvertLeft", s.encoders.invertLeft, 0, 1);
    f("encoderInvertRight", s.encoders.invertRight, 0, 1);
    f("encoderLeftCountsPerRev", s.encoders.leftCountsPerRev, 0, 1000000);
    f("encoderRightCountsPerRev", s.encoders.rightCountsPerRev, 0, 1000000);
    f("wheelDiameterMm", s.encoders.wheelDiameterMm, 0, 1000);
    f("speedControl", s.speed.enabled, 0, 1);
    f("forwardPitchSign", s.speed.forwardPitchSign, -1, 1);
    f("speedGain", s.speed.gain, .1, 20);
    f("maxDriveSpeed", s.speed.maxSpeed, .01, 1);
    f("maxSpeedLean", s.speed.maxLean, .1, 3);
    f("positionHold", s.hold.enabled, 0, 1);
    f("positionGain", s.hold.gain, .1, 4);
    f("maxHoldSpeed", s.hold.maxSpeed, .005, .15);
    f("armAngle", s.safety.armAngle, 1, 15);
    f("armConfirmMs", s.safety.armConfirmMs, 100, 10000);
    f("recoveryAngle", s.safety.recoveryAngle, 1, 45);
    f("fallAngle", s.safety.fallAngle, 5, 45);
    f("commandTimeoutMs", s.safety.commandTimeoutMs, 150, 1500);
    f("watchdogPeriods", s.safety.watchdogPeriods, 2, 10);
    f("lowBatteryV", s.safety.lowBatteryV, 0, 18);
    f("autoBalance", s.safety.autoBalance, 0, 1);
    f("waveform", s.simulation.waveform, 0, 4);
    f("amplitude", s.simulation.amplitude, 0, 30);
    f("waveHz", s.simulation.frequency, .05, 10);
    f("waveOffset", s.simulation.offset, -20, 20);
    f("noise", s.simulation.noise, 0, 8);
    f("disturbance", s.simulation.disturbance, -30, 30);
}

inline bool validSettings(const Settings& s) {
    bool valid = true;
    const auto check = [&](const char*, auto v, double min, double max) {
        const double n = static_cast<double>(v);
        valid &= std::isfinite(n) && n >= min - 1e-6 && n <= max + 1e-6;
    };
    settingFields(s, check);
    pidFields(s.digital, check);
    pidFields(s.analog, check);
    pidFields(s.simulated, check);
    if (s.hold.enabled && !s.speed.enabled) return false;
    const auto& e = s.encoders;
    if (s.speed.enabled && (!e.enabled || e.leftCountsPerRev <= 0 ||
        e.rightCountsPerRev <= 0 || e.wheelDiameterMm <= 0)) return false;
    return valid && s.speed.forwardPitchSign && s.imu.tiltAxis != s.imu.upAxis &&
        s.imu.gyroAxis != s.imu.tiltAxis && s.imu.gyroAxis != s.imu.upAxis &&
        s.imu.tiltSign && s.imu.upSign && s.imu.gyroSign && s.motion.balanceSign &&
        s.motor.left.minimum <= s.motor.left.maximum &&
        s.motor.right.minimum <= s.motor.right.maximum &&
        s.safety.armAngle < s.safety.fallAngle &&
        s.safety.armAngle <= s.safety.recoveryAngle && s.safety.recoveryAngle <= s.safety.fallAngle &&
        std::abs(s.motion.trim) + s.motion.driveAngle < s.safety.fallAngle &&
        s.telemetryHz <= s.controlHz;
}

inline float limit(float value, float max = 1.f) {
    return std::clamp(value, -max, max);
}

inline float motorCommandLimit(const MotorConfig& config) {
    return std::min({1.f, config.left.maximum / config.left.compensation,
                     config.right.maximum / config.right.compensation});
}
