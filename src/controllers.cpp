#include "controllers.h"

bool DigitalPIDController::begin() {
    enabled_ = false;
    reset();
    return true;
}

bool DigitalPIDController::configure(const PIDConfig& config) {
    constexpr float epsilon = 1e-8f;
    retuned_ = enabled_ && config.i && config.ki > epsilon &&
        (config.kp != config_.kp || config.kd != config_.kd || config.d != config_.d ||
         config.p != config_.p || config.i != config_.i || config.ki != config_.ki ||
         config.deadband != config_.deadband ||
         config.derivativeOnMeasurement != config_.derivativeOnMeasurement);
    if (config.derivativeOnMeasurement != config_.derivativeOnMeasurement ||
        config.d != config_.d) derivative_ = 0;
    config_ = config;
    if (!config_.i || config_.ki <= epsilon) {
        integral_ = 0;
    } else {
        integral_ = limit(integral_, config_.integralLimit);
    }
    return true;
}

void DigitalPIDController::reset() {
    sample_ = {};
    integral_ = derivative_ = previousError_ = 0;
    havePrevious_ = retuned_ = false;
}

void DigitalPIDController::resetIntegral() {
    integral_ = 0;
    retuned_ = false;
}

void DigitalPIDController::setEnabled(bool enable) {
    if (enabled_ != enable) reset();
    enabled_ = enable;
}

PIDResult DigitalPIDController::update(const PIDInput& input, float dt) {
    const float lastOutput = sample_.result.output;
    sample_ = {};
    sample_.input = input;
    auto& out = sample_.result;
    if (!input.valid || !std::isfinite(input.angle) || !std::isfinite(input.setpoint) ||
        !std::isfinite(input.rate) || !std::isfinite(dt) || dt <= 0) {
        out.fault = enabled_;
        return out;
    }

    out.error = input.setpoint - input.angle;
    if (!enabled_) return out;
    const float error = std::abs(out.error) <= config_.deadband ? 0 : out.error;
    const float slope = config_.derivativeOnMeasurement ? -input.rate :
        (havePrevious_ ? (error - previousError_) / dt : 0);
    previousError_ = error;
    havePrevious_ = true;
    constexpr float twoPi = 6.283185307f;
    const float alpha = config_.derivativeHz > 0 ?
        -std::expm1(-twoPi * dt * config_.derivativeHz) : 1;
    derivative_ += alpha * (slope - derivative_);

    sample_.p = config_.p ? config_.kp * error : 0;
    // Include the extra P contribution in anti-windup and saturation.
    if (kind_ == ControllerKind::Digital) {
        sample_.fallBoost = limit(sample_.p * input.fallBoostFraction, .05f);
        sample_.p += sample_.fallBoost;
    }
    sample_.d = config_.d ? config_.kd * derivative_ : 0;
    if (retuned_ && std::isfinite(lastOutput)) {
        integral_ = limit(lastOutput - sample_.p - sample_.d, config_.integralLimit);
    }
    retuned_ = false;
    if (config_.i && config_.ki > 0) {
        const float proposedI = limit(integral_ + config_.ki * error * dt, config_.integralLimit);
        const float proposed = sample_.p + proposedI + sample_.d;
        if (!((proposed > config_.outputLimit && proposedI > integral_) ||
              (proposed < -config_.outputLimit && proposedI < integral_))) {
            integral_ = proposedI;
        }
    }

    sample_.i = sample_.integral = integral_;
    sample_.derivative = derivative_;
    sample_.raw = sample_.p + sample_.i + sample_.d;
    sample_.terms = Source::Calculated;
    out.output = limit(sample_.raw, config_.outputLimit);
    out.saturated = out.output != sample_.raw;
    out.valid = std::isfinite(sample_.raw);
    out.fault = !out.valid;
    if (!out.valid) out.output = NAN;
    return out;
}

bool VoltageMap::valid() const {
    return std::isfinite(voltsPerUnit) && voltsPerUnit > 0 && std::isfinite(offset) &&
        range.contains(zero + offset);
}
float VoltageMap::encode(float physical, bool& clipped) const {
    const float volts = zero + offset + (invert ? -1 : 1) * physical * voltsPerUnit;
    clipped |= !range.contains(volts);
    return std::clamp(volts, range.min, range.max);
}
bool VoltageMap::decode(float volts, float& physical) const {
    if (!valid() || !range.contains(volts)) return false;
    physical = (invert ? -1 : 1) * (volts - zero - offset) / voltsPerUnit;
    return std::isfinite(physical);
}

bool AnalogPIDController::begin() {
    ready_ = enabled_ = fault_ = false;
    sample_ = {};
    if (!dac_ || !adc_ || !circuit_) return false;
    const auto prepare = [](auto& device, const AnalogChannel& c) {
        return c.map.valid() && c.converter.range.contains(c.map.range.min) &&
            c.converter.range.contains(c.map.range.max) && device.configure(c.converter);
    };
    if (!circuit_->begin() || !circuit_->setEnabled(false) || !dac_->begin() || !adc_->begin() ||
        !prepare(*dac_, hardware_.first) || !prepare(*adc_, hardware_.output) ||
        (hardware_.input == AnalogInput::SeparateAngles &&
         !prepare(*dac_, hardware_.second))) return false;
    for (size_t i = 0; i < hardware_.taps.size(); ++i) {
        auto channel = hardware_.tapChannels[i];
        if (hardware_.taps[i] < 0) continue;
        channel.channel = hardware_.taps[i];
        if (!channel.range.valid() || !adc_->configure(channel)) return false;
    }
    bool clipped = false;
    float volts, output;
    ready_ = write(hardware_.first, 0, 0, clipped) &&
        (hardware_.input != AnalogInput::SeparateAngles ||
         write(hardware_.second, 0, 1, clipped)) &&
        adc_->readVolts(hardware_.output.converter.channel, volts) &&
        hardware_.output.map.decode(volts, output);
    return healthy();
}

bool AnalogPIDController::configure(const PIDConfig& config) {
    outputLimit_ = config.outputLimit;
    if (!healthy()) return false;
    if (circuit_->apply(config)) return true;
    fault_ = true;
    return false;
}

bool AnalogPIDController::write(const AnalogChannel& c, float value, size_t index, bool& clipped) {
    const float volts = c.map.encode(value, clipped);
    if (!dac_->writeVolts(c.converter.channel, volts)) return false;
    sample_.dac[index] = volts;
    return true;
}

PIDResult AnalogPIDController::update(const PIDInput& input, float) {
    sample_.input = input;
    sample_.result = {};
    if (!enabled_) return sample_.result;
    bool clipped = false;
    auto& out = sample_.result;
    const bool separate = hardware_.input == AnalogInput::SeparateAngles;
    out.error = input.setpoint - input.angle;
    if (!healthy() || !input.valid || !std::isfinite(out.error) ||
        !write(hardware_.first, separate ? input.angle : out.error, 0, clipped) ||
        (separate && !write(hardware_.second, input.setpoint, 1, clipped)) ||
        !adc_->readVolts(hardware_.output.converter.channel, sample_.adcVolts) ||
        !hardware_.output.map.decode(sample_.adcVolts, sample_.analogOutput)) {
        sample_ = {};
        sample_.input = input;
        sample_.result.fault = fault_ = true;
        return sample_.result;
    }
    for (size_t i = 0; i < hardware_.taps.size(); ++i) {
        const auto index = tap_++ % hardware_.taps.size();
        const int8_t channel = hardware_.taps[index];
        if (channel < 0) continue;
        float volts;
        sample_.taps[index] = adc_->readVolts(channel, volts) &&
            hardware_.tapChannels[index].range.contains(volts) ? volts : NAN;
        break;
    }
    circuit_->collect(sample_);
    sample_.raw = sample_.analogOutput;
    out.output = limit(sample_.analogOutput, outputLimit_);
    out.saturated = clipped || out.output != sample_.analogOutput;
    out.valid = true;
    return out;
}

void AnalogPIDController::reset() {
    sample_ = {};
    if (ready_) circuit_->reset();
}
void AnalogPIDController::resetIntegral() {
    if (ready_ && (capabilities() & IntegralReset)) circuit_->resetIntegral();
}
void AnalogPIDController::setEnabled(bool enable) {
    enabled_ = enable && healthy();
    if (ready_ && !circuit_->setEnabled(enabled_)) fault_ = true;
    if (!enabled_) {
        sample_ = {};
        if (ready_) {
            bool clipped = false;
            if (!write(hardware_.first, 0, 0, clipped) ||
                (hardware_.input == AnalogInput::SeparateAngles &&
                 !write(hardware_.second, 0, 1, clipped))) fault_ = true;
        }
    }
}
uint32_t AnalogPIDController::capabilities() const {
    return ready_ ? circuit_->capabilities() | Saturation | VoltageTelemetry : 0;
}
bool AnalogPIDController::healthy() const {
    return ready_ && !fault_ && circuit_->healthy() && dac_->healthy() && adc_->healthy();
}

PIDInput SimulationInput::sample(const SimulationConfig& s, float dt, float motor, uint64_t now) {
    constexpr float twoPi = 6.283185307f;
    constexpr float radians = .01745329252f;
    seconds_ += std::min(dt, .1f);
    phase_ = std::fmod(phase_ + dt * s.frequency, 1.f);
    const float impulse = pending_;
    pending_ = 0;
    if (s.waveform == Waveform::Plant) {
        angle_ += impulse;
        rate_ += (430 * std::sin(angle_ * radians) + 200 * motor - 2 * rate_) * dt;
        angle_ += rate_ * dt;
        if (std::abs(angle_) >= 90) {
            angle_ = limit(angle_, 90);
            rate_ = 0;
        }
    } else {
        float wave = 0;
        switch (s.waveform) {
            case Waveform::Sine: wave = std::sin(twoPi * phase_); break;
            case Waveform::Square: wave = phase_ < .5f ? 1 : -1; break;
            case Waveform::Triangle: wave = 1 - 4 * std::abs(phase_ - .5f); break;
            case Waveform::Step: wave = seconds_ * s.frequency >= 1.f ? 1 : 0; break;
            case Waveform::Plant: break;
        }
        angle_ = s.amplitude * wave + impulse;
        rate_ = (angle_ - previous_) / dt;
        previous_ = angle_;
    }
    noiseState_ = 1664525u * noiseState_ + 1013904223u;
    const float noise = (static_cast<float>(noiseState_ >> 16) / 32767.5f - 1) * s.noise;
    return {0, angle_ + s.offset + noise, rate_, now, true};
}
