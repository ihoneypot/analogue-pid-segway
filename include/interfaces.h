#pragma once
#include "settings.h"
#include <array>
#include <cmath>

enum class Source : uint8_t { Unavailable, Calculated, Measured, Estimated, Simulated };

struct PIDInput {
    float setpoint = 0, angle = 0, rate = 0;
    uint64_t timestampUs = 0;
    bool valid = false;
    float fallBoostFraction = 0;
};

struct PIDResult {
    float error = NAN, output = NAN;
    bool saturated = false, valid = false, fault = false;
};
struct PIDTelemetry {
    PIDInput input{};
    PIDResult result{};
    float p = NAN, i = NAN, d = NAN, raw = NAN, integral = NAN, derivative = NAN;
    float fallBoost = NAN;
    float dac[2]{NAN, NAN}, adcVolts = NAN, analogOutput = NAN, wiper[3]{NAN, NAN, NAN};
    std::array<float, 11> taps;
    Source terms = Source::Unavailable;

    PIDTelemetry() { taps.fill(NAN); }
};
enum PIDCapability : uint32_t {
    Gains = 1 << 0, BranchTelemetry = 1 << 1, IntegralReset = 1 << 2,
    AntiWindup = 1 << 3, DerivativeFilter = 1 << 4, Saturation = 1 << 5,
    BranchEnable = 1 << 6, HardwareCalibration = 1 << 7, VoltageTelemetry = 1 << 8
};

class IPIDController {
public:
    virtual ~IPIDController() = default;
    virtual bool begin() = 0;
    virtual bool configure(const PIDConfig&) = 0;
    virtual PIDResult update(const PIDInput&, float dt) = 0;
    virtual void reset() = 0;
    virtual void setEnabled(bool enable) = 0;
    virtual void resetIntegral() {}
    virtual PIDTelemetry telemetry() const = 0;
    virtual uint32_t capabilities() const = 0;
    virtual bool healthy() const = 0;
    virtual ControllerKind kind() const = 0;
};

struct MotorTelemetry {
    float command[2]{}, pwm[2]{}, direction[2]{NAN, NAN}, current[2]{NAN, NAN};
};
enum MotorCapability : uint32_t {
    Brake = 1 << 0, PwmConfig = 1 << 1, CurrentSense = 1 << 2, MotorFaultInput = 1 << 3,
    HardwareDeadTime = 1 << 4, TemperatureSense = 1 << 5
};
class IMotorDriver {
public:
    virtual ~IMotorDriver() = default;
    virtual bool begin() = 0;
    virtual bool configure(const MotorConfig&, int motorRampMs) = 0;
    virtual void setOutputs(float left, float right) = 0;
    virtual void setEnabled(bool enable) = 0;
    virtual void stop() = 0;
    virtual void brake() = 0;
    virtual void sampleAux() {}
    virtual MotorTelemetry telemetry() const = 0;
    virtual uint32_t capabilities() const = 0;
    virtual bool healthy() const = 0;
    virtual const char* name() const = 0;
    virtual float commandLimit() const { return 1.f; }
};

struct VoltageRange {
    float min = 0, max = 0;
    bool valid() const { return std::isfinite(min) && std::isfinite(max) && min < max; }
    bool contains(float v) const { return valid() && v >= min && v <= max; }
};
struct ConverterChannel {
    uint8_t channel;
    VoltageRange range;
    unsigned resolutionBits = 0, sampleHz = 0;
    float calibrationGain = 1, calibrationOffset = 0;
};
class IDAC {
public:
    virtual ~IDAC() = default;
    virtual bool begin() = 0;
    virtual bool configure(const ConverterChannel&) = 0;
    virtual bool writeVolts(uint8_t channel, float volts) = 0;
    virtual bool healthy() const = 0;
    bool writeNormalized(const ConverterChannel& c, float value) {
        return std::isfinite(value) && std::abs(value) <= 1 && c.range.valid() &&
            writeVolts(c.channel, c.range.min + (value + 1) * .5f * (c.range.max - c.range.min));
    }
};
class IADC {
public:
    virtual ~IADC() = default;
    virtual bool begin() = 0;
    virtual bool configure(const ConverterChannel&) = 0;
    virtual bool readVolts(uint8_t channel, float& volts) = 0;
    virtual bool healthy() const = 0;
    bool readNormalized(const ConverterChannel& c, float& value) {
        float volts;
        if (!readVolts(c.channel, volts) || !c.range.contains(volts)) return false;
        value = 2 * (volts - c.range.min) / (c.range.max - c.range.min) - 1;
        return true;
    }
};
struct PotChannel { uint8_t channel; uint16_t maxWiper; float minOhms, maxOhms; };
class IDigitalPot {
public:
    virtual ~IDigitalPot() = default;
    virtual bool begin() = 0;
    virtual bool configure(const PotChannel&) = 0;
    virtual bool writeWiper(uint8_t channel, uint16_t position) = 0;
    virtual bool readWiper(uint8_t, uint16_t&) { return false; }
    virtual bool healthy() const = 0;
};
