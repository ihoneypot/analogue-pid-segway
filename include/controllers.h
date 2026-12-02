#pragma once
#include "interfaces.h"

class DigitalPIDController final : public IPIDController {
public:
    explicit DigitalPIDController(ControllerKind kind = ControllerKind::Digital) : kind_(kind) {}
    bool begin() override;
    bool configure(const PIDConfig&) override;
    PIDResult update(const PIDInput&, float dt) override;
    void reset() override;
    void resetIntegral() override;
    void setEnabled(bool enable) override;
    PIDTelemetry telemetry() const override { return sample_; }
    uint32_t capabilities() const override {
        return Gains | BranchTelemetry | IntegralReset | AntiWindup | DerivativeFilter |
            Saturation | BranchEnable;
    }
    bool healthy() const override { return !sample_.result.fault; }
    ControllerKind kind() const override { return kind_; }

private:
    ControllerKind kind_;
    PIDConfig config_{};
    PIDTelemetry sample_;
    float integral_ = 0, derivative_ = 0, previousError_ = 0;
    bool enabled_ = false, havePrevious_ = false, retuned_ = false;
};

class SimulatedPIDController final : public IPIDController {
public:
    bool begin() override { return digital_.begin(); }
    bool configure(const PIDConfig& p) override { return digital_.configure(p); }
    PIDResult update(const PIDInput& in, float dt) override { return digital_.update(in, dt); }
    void reset() override { digital_.reset(); }
    void resetIntegral() override { digital_.resetIntegral(); }
    void setEnabled(bool enabled) override { digital_.setEnabled(enabled); }
    PIDTelemetry telemetry() const override { return digital_.telemetry(); }
    uint32_t capabilities() const override { return digital_.capabilities(); }
    bool healthy() const override { return digital_.healthy(); }
    ControllerKind kind() const override { return ControllerKind::Simulation; }
private:
    DigitalPIDController digital_{ControllerKind::Simulation};
};

enum class AnalogInput { SeparateAngles, Error };

struct VoltageMap {
    VoltageRange range;
    float zero = 0, voltsPerUnit = 0, offset = 0;
    bool invert = false;
    bool valid() const;
    float encode(float physical, bool& clipped) const;
    bool decode(float volts, float& physical) const;
};
struct AnalogChannel { ConverterChannel converter{}; VoltageMap map{}; };
struct AnalogConfig {
    AnalogInput input = AnalogInput::Error;
    AnalogChannel first{}, second{}, output{};
    std::array<int8_t, 11> taps{{-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1}};
    std::array<ConverterChannel, 11> tapChannels{};
};

// Implement this alongside the real circuit. It owns the transfer functions,
// resistance/wiper calibration, and any hardware switches or reset signals.
class IAnalogCircuit {
public:
    virtual ~IAnalogCircuit() = default;
    virtual bool begin() = 0;
    virtual bool apply(const PIDConfig&) = 0;
    virtual bool setEnabled(bool) = 0;
    virtual void reset() = 0;
    virtual void resetIntegral() {}
    virtual bool healthy() const = 0;
    virtual uint32_t capabilities() const = 0;
    virtual void collect(PIDTelemetry&) const {}
};

class AnalogPIDController final : public IPIDController {
public:
    AnalogPIDController() = default;
    AnalogPIDController(IDAC& dac, IADC& adc, IAnalogCircuit& circuit, const AnalogConfig& config)
        : dac_(&dac), adc_(&adc), circuit_(&circuit), hardware_(config) {}
    bool begin() override;
    bool configure(const PIDConfig&) override;
    PIDResult update(const PIDInput&, float dt) override;
    void reset() override;
    void resetIntegral() override;
    void setEnabled(bool enable) override;
    PIDTelemetry telemetry() const override { return sample_; }
    uint32_t capabilities() const override;
    bool healthy() const override;
    ControllerKind kind() const override { return ControllerKind::Analog; }
private:
    bool write(const AnalogChannel&, float, size_t, bool&);
    IDAC* dac_ = nullptr;
    IADC* adc_ = nullptr;
    IAnalogCircuit* circuit_ = nullptr;
    AnalogConfig hardware_{};
    PIDTelemetry sample_;
    float outputLimit_ = 1;
    size_t tap_ = 0;
    bool ready_ = false, fault_ = false, enabled_ = false;
};

class SimulationInput {
public:
    PIDInput sample(const SimulationConfig&, float dt, float motor, uint64_t now);
    void reset() { *this = {}; }
    void disturb(float degrees) { pending_ += degrees; }
private:
    float phase_ = 0, seconds_ = 0, angle_ = 0, rate_ = 0, previous_ = 0, pending_ = 0;
    uint32_t noiseState_ = 2531011;
};
