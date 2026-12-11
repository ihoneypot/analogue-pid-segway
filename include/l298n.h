#pragma once
#include "interfaces.h"

class L298NMotorDriver final : public IMotorDriver {
public:
    bool begin() override;
    bool configure(const MotorConfig&) override;
    void setOutputs(float left, float right) override;
    void setEnabled(bool enable) override;
    void stop() override;
    void brake() override;
    MotorTelemetry telemetry() const override { return sample_; }
    uint32_t capabilities() const override { return Brake | PwmConfig; }
    bool healthy() const override { return ready_; }
    const char* name() const override { return "L298N"; }
    float commandLimit() const override { return motorCommandLimit(config_); }

private:
    void apply(size_t motor, const MotorChannelConfig&, float command);
    bool setEnableLevel(size_t motor, bool high = false);
    bool setInputLevel(size_t input, bool high = false);
    bool clearInputs(size_t motor);
    bool pwm(size_t input, uint32_t duty);

    MotorConfig config_{};
    MotorTelemetry sample_{};
    std::array<bool, 4> attached_{};
    int frequency_ = 0;
    bool enabled_ = false, ready_ = false;
};
