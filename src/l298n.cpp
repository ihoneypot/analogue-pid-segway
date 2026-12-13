#include "l298n.h"
#include "board.h"
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_rom_sys.h>
#include <iterator>

namespace {
constexpr ledc_mode_t speedMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t timer = LEDC_TIMER_0;
constexpr ledc_timer_bit_t resolution = LEDC_TIMER_10_BIT;
constexpr uint32_t fullDuty = 1u << resolution;
constexpr unsigned enableOffUs = 10;
constexpr board::L298NPins pins[]{board::l298nLeft, board::l298nRight};
constexpr int inputs[]{pins[0].inA, pins[0].inB, pins[1].inA, pins[1].inB};

bool gpioLow(int pin) {
    const auto gpio = gpio_num_t(pin);
    return gpio_set_level(gpio, 0) == ESP_OK && gpio_set_direction(gpio, GPIO_MODE_OUTPUT) == ESP_OK;
}
}

bool L298NMotorDriver::begin() {
    enabled_ = ready_ = false;
    bool ok = true;
    for (const auto& channel : pins) ok &= gpioLow(channel.enable);
    for (int input : inputs) ok &= gpioLow(input);
    return ok && configure(config_);
}

bool L298NMotorDriver::configure(const MotorConfig& config) {
    if (enabled_) return false;
    stop();
    if (frequency_ == 0) {
        ledc_timer_config_t setup{};
        setup.speed_mode = speedMode;
        setup.timer_num = timer;
        setup.duty_resolution = resolution;
        setup.freq_hz = config.frequency;
        setup.clk_cfg = LEDC_AUTO_CLK;
        if (ledc_timer_config(&setup) != ESP_OK) return ready_ = false;
    } else if (frequency_ != config.frequency &&
               ledc_set_freq(speedMode, timer, config.frequency) != ESP_OK) {
        return ready_ = false;
    }
    frequency_ = config.frequency;

    bool ok = true;
    for (size_t input = 0; input < attached_.size(); ++input) {
        if (!attached_[input]) {
            ledc_channel_config_t setup{};
            setup.gpio_num = inputs[input];
            setup.channel = ledc_channel_t(input);
            setup.speed_mode = speedMode;
            setup.timer_sel = timer;
            attached_[input] = ledc_channel_config(&setup) == ESP_OK;
        }
        ok &= attached_[input];
        ok &= setInputLevel(input);
    }
    for (size_t motor = 0; motor < std::size(pins); ++motor) ok &= setEnableLevel(motor);
    if (ok) config_ = config;
    return ready_ = ok;
}

bool L298NMotorDriver::setEnableLevel(size_t motor, bool high) {
    return gpio_set_level(gpio_num_t(pins[motor].enable), high) == ESP_OK;
}

bool L298NMotorDriver::setInputLevel(size_t input, bool high) {
    if (!attached_[input]) return !high && gpioLow(inputs[input]);
    return ledc_stop(speedMode, ledc_channel_t(input), high) == ESP_OK;
}

bool L298NMotorDriver::clearInputs(size_t motor) {
    const bool a = setInputLevel(2 * motor);
    const bool b = setInputLevel(2 * motor + 1);
    return a && b;
}

bool L298NMotorDriver::pwm(size_t input, uint32_t duty) {
    if (duty == fullDuty) return setInputLevel(input, true);
    const auto channel = ledc_channel_t(input);
    return ledc_set_duty(speedMode, channel, duty) == ESP_OK &&
        ledc_update_duty(speedMode, channel) == ESP_OK;
}

void L298NMotorDriver::apply(size_t motor, const MotorChannelConfig& config, float command) {
    const float normalized = limit(command);
    const float magnitude = std::abs(normalized);
    const bool reverse = (normalized < 0) != config.invert;
    const float direction = reverse ? -1 : 1;
    const float nominalDuty = std::min(magnitude * config.compensation, config.maximum);
    // With breakaway compensation enabled, reject small demands and use a lower release threshold.
    const float start = std::min(.035f, .20f * config.minimum);
    const float release = .75f * start;
    const float threshold = sample_.direction[motor] == direction ? release : start;
    float duty = 0;
    if (magnitude > .001f && nominalDuty > threshold) {
        duty = nominalDuty;
        // Blend from the breakaway duty back to the original response at twice the minimum.
        const float blendEnd = std::min(2 * config.minimum, config.maximum);
        if (nominalDuty < blendEnd) {
            const float blend = (nominalDuty - release) / (blendEnd - release);
            duty = config.minimum + blend * (blendEnd - config.minimum);
        }
    }
    const auto ticks = static_cast<uint32_t>(std::lround(duty * fullDuty));
    sample_.command[motor] = normalized;
    sample_.pwm[motor] = float(ticks) / fullDuty;
    if (ticks == 0) {
        ready_ &= setEnableLevel(motor);
        ready_ &= clearInputs(motor);
        sample_.direction[motor] = NAN;
        return;
    }

    const size_t active = 2 * motor + reverse;
    if (sample_.direction[motor] != direction) {
        ready_ = setEnableLevel(motor);
        esp_rom_delay_us(enableOffUs);
        // The opposite input stays low, so PWM off time brakes and recirculates motor current.
        ready_ = ready_ && clearInputs(motor) && pwm(active, ticks) && setEnableLevel(motor, true);
        if (ready_) sample_.direction[motor] = direction;
        return;
    }
    ready_ = pwm(active, ticks);
}

void L298NMotorDriver::setOutputs(float left, float right) {
    if (!enabled_ || !ready_ || !std::isfinite(left) || !std::isfinite(right)) {
        stop();
        return;
    }
    apply(0, config_.left, left);
    if (ready_) apply(1, config_.right, right);
    if (!ready_) stop();
}

void L298NMotorDriver::setEnabled(bool enable) {
    stop();
    enabled_ = enable && ready_;
}

void L298NMotorDriver::stop() {
    for (size_t motor = 0; motor < std::size(pins); ++motor) ready_ &= setEnableLevel(motor);
    for (size_t motor = 0; motor < std::size(pins); ++motor) ready_ &= clearInputs(motor);
    sample_ = {};
}

void L298NMotorDriver::brake() {
    if (!enabled_ || !ready_) return;
    stop();
    esp_rom_delay_us(enableOffUs);
    for (size_t motor = 0; motor < std::size(pins) && ready_; ++motor) ready_ = setEnableLevel(motor, true);
    if (!ready_) stop();
}
