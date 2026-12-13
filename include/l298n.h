#pragma once
#include "interfaces.h"

// Only the extra duty used to overcome friction ramps in. A large catch
// command keeps its full response, even on the first frame of a reversal.
inline float compensatedDuty(const MotorChannelConfig& c, float magnitude,
                             bool sameDirection, uint64_t elapsedUs, int rampMs = defaultMotorRampMs) {
    const float nominal = std::min(magnitude * c.compensation, c.maximum);
    const float start = std::min(.035f, .20f * c.minimum);
    const float release = .75f * start;
    if (magnitude <= .001f || nominal <= (sameDirection ? release : start)) return 0;
    const float blendEnd = std::min(2 * c.minimum, c.maximum);
    if (nominal >= blendEnd) return nominal;

    const float blend = (nominal - release) / (blendEnd - release);
    const float full = c.minimum + blend * (blendEnd - c.minimum);
    const float demand = std::min(1.f, (nominal - release) / (c.minimum - release));
    const float held = sameDirection ? std::min(1.f, elapsedUs / (rampMs * 1000.f)) : 0;
    return std::min(c.maximum, nominal + std::max(demand, held) * (full - nominal));
}

class L298NMotorDriver final : public IMotorDriver {
public:
    bool begin() override;
    bool configure(const MotorConfig&, int motorRampMs) override;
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
    void apply(size_t motor, const MotorChannelConfig&, float command, uint64_t now);
    bool setEnableLevel(size_t motor, bool high = false);
    bool setInputLevel(size_t input, bool high = false);
    bool clearInputs(size_t motor);
    bool pwm(size_t input, uint32_t duty);

    MotorConfig config_{};
    int rampMs_ = defaultMotorRampMs;
    MotorTelemetry sample_{};
    std::array<uint64_t, 2> startedUs_{};
    std::array<bool, 4> attached_{};
    int frequency_ = 0;
    bool enabled_ = false, ready_ = false;
};
