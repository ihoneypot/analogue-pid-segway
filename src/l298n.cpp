#include "l298n.h"
#include "board.h"
#include <driver/gpio.h>
#include <driver/ledc.h>
#include <esp_rom_sys.h>

namespace {
constexpr ledc_mode_t speedMode = LEDC_LOW_SPEED_MODE;
constexpr ledc_timer_t timer = LEDC_TIMER_0;
constexpr ledc_timer_bit_t resolution = LEDC_TIMER_10_BIT;
constexpr uint32_t fullDuty = 1u << resolution;
constexpr unsigned enableOffUs = 10;
constexpr board::L298NPins pins[]{board::l298nLeft, board::l298nRight};

bool gpioLow(int pin) {
    const auto gpio = gpio_num_t(pin);
    return gpio_set_level(gpio, 0) == ESP_OK && gpio_set_direction(gpio, GPIO_MODE_OUTPUT) == ESP_OK;
}
}

bool L298NMotorDriver::begin() {
    enabled_ = ready_ = false;
    bool ok = true;
    for (const auto& channel : pins) ok &= gpioLow(channel.enable);
    for (const auto& channel : pins) {
        ok &= gpioLow(channel.inA);
        ok &= gpioLow(channel.inB);
    }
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
    for (size_t motor = 0; motor < attached_.size(); ++motor) {
        if (!attached_[motor]) {
            ledc_channel_config_t setup{};
            setup.gpio_num = pins[motor].enable;
            setup.channel = ledc_channel_t(motor);
            setup.speed_mode = speedMode;
            setup.timer_sel = timer;
            attached_[motor] = ledc_channel_config(&setup) == ESP_OK;
        }
        ok &= attached_[motor];
        ok &= setEnableLevel(motor);
        ok &= setInputs(motor, false, false);
    }
    if (ok) config_ = config;
    return ready_ = ok;
}

bool L298NMotorDriver::setEnableLevel(size_t motor, bool high) {
    if (!attached_[motor]) return !high && gpioLow(pins[motor].enable);
    return ledc_stop(speedMode, ledc_channel_t(motor), high) == ESP_OK;
}

bool L298NMotorDriver::setInputs(size_t motor, bool inA, bool inB) {
    const bool a = gpio_set_level(gpio_num_t(pins[motor].inA), inA) == ESP_OK;
    const bool b = gpio_set_level(gpio_num_t(pins[motor].inB), inB) == ESP_OK;
    return a && b;
}

bool L298NMotorDriver::pwm(size_t motor, uint32_t duty) {
    if (duty == fullDuty) return setEnableLevel(motor, true);
    const auto channel = ledc_channel_t(motor);
    return ledc_set_duty(speedMode, channel, duty) == ESP_OK &&
        ledc_update_duty(speedMode, channel) == ESP_OK;
}

void L298NMotorDriver::apply(size_t motor, const MotorChannelConfig& config, float command) {
    const float normalized = limit(command);
    const float magnitude = std::abs(normalized);
    const float duty = magnitude > .001f ?
        std::clamp(magnitude * config.compensation, config.minimum, config.maximum) : 0;
    const auto ticks = static_cast<uint32_t>(std::lround(duty * fullDuty));
    sample_.command[motor] = normalized;
    sample_.pwm[motor] = float(ticks) / fullDuty;
    if (ticks == 0) {
        ready_ &= setEnableLevel(motor);
        ready_ &= setInputs(motor, false, false);
        sample_.direction[motor] = NAN;
        return;
    }

    const bool reverse = (normalized < 0) != config.invert;
    const float direction = reverse ? -1 : 1;
    if (sample_.direction[motor] != direction) {
        if (!setEnableLevel(motor)) {
            ready_ = false;
            return;
        }
        // Let the bridge disable before changing direction or leaving brake.
        esp_rom_delay_us(enableOffUs);
        if (!setInputs(motor, !reverse, reverse)) {
            ready_ = false;
            return;
        }
        sample_.direction[motor] = direction;
    }
    ready_ = pwm(motor, ticks);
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
    for (size_t motor = 0; motor < attached_.size(); ++motor) ready_ &= setEnableLevel(motor);
    for (size_t motor = 0; motor < attached_.size(); ++motor) ready_ &= setInputs(motor, false, false);
    sample_ = {};
}

void L298NMotorDriver::brake() {
    if (!enabled_ || !ready_) return;
    stop();
    esp_rom_delay_us(enableOffUs);
    for (size_t motor = 0; motor < attached_.size() && ready_; ++motor) ready_ = setEnableLevel(motor, true);
    if (!ready_) stop();
}
