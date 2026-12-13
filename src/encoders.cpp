#include "encoders.h"
#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_intr_alloc.h>
#include <esp_log.h>
#include <soc/gpio_reg.h>
#include <soc/soc.h>

namespace {
// Index by previous AB followed by current AB. Two-bit jumps are discarded.
DRAM_ATTR const int8_t steps[]{
     0,  1, -1,  0,
    -1,  0,  0,  1,
     1,  0,  0, -1,
     0, -1,  1,  0
};

uint8_t IRAM_ATTR phase(uint32_t inputs, uint32_t a, uint32_t b) {
    return ((inputs & a) ? 2 : 0) | ((inputs & b) ? 1 : 0);
}
}

void IRAM_ATTR WheelEncoders::edge(void* arg) {
    auto& channel = *static_cast<Channel*>(arg);
    const uint8_t next = phase(REG_READ(GPIO_IN_REG), channel.maskA, channel.maskB);
    const auto step = steps[(channel.phase << 2) | next];
    if (step) channel.ticks = channel.ticks + step;
    else channel.rejectedEdges = channel.rejectedEdges + 1;
    channel.phase = next;
}

void WheelEncoders::setEnabled(bool enable) {
    if (enabled_ == enable) return;
    if (!enable) {
        for (auto& channel : channels_) {
            gpio_isr_handler_remove(static_cast<gpio_num_t>(channel.pins.a));
            gpio_isr_handler_remove(static_cast<gpio_num_t>(channel.pins.b));
#if SOC_GPIO_SUPPORT_PIN_GLITCH_FILTER
            for (auto& filter : channel.filters) {
                if (!filter) continue;
                gpio_glitch_filter_disable(filter);
                gpio_del_glitch_filter(filter);
                filter = nullptr;
            }
#endif
        }
        enabled_ = false;
        return;
    }

    gpio_config_t input{};
    for (const auto& channel : channels_) input.pin_bit_mask |= channel.maskA | channel.maskB;
    input.mode = GPIO_MODE_INPUT;
    input.pull_up_en = GPIO_PULLUP_ENABLE;
    if (gpio_config(&input) != ESP_OK) return;
    const auto service = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
    if (service != ESP_OK && service != ESP_ERR_INVALID_STATE) return;

    speedAtUs_ = previousWindowUs_ = 0;
    for (auto& channel : channels_) {
        channel.ticks = channel.lastTicks = 0;
        channel.rejectedEdges = 0;
        channel.count = channel.speedOrigin = 0;
        channel.ticksPerSecond = channel.ticksPerSecondSquared = NAN;
        const auto a = static_cast<gpio_num_t>(channel.pins.a);
        const auto b = static_cast<gpio_num_t>(channel.pins.b);
#if SOC_GPIO_SUPPORT_PIN_GLITCH_FILTER
        const gpio_num_t pins[]{a, b};
        for (size_t i = 0; i < channel.filters.size(); ++i) {
            const gpio_pin_glitch_filter_config_t config{GLITCH_FILTER_CLK_SRC_DEFAULT, pins[i]};
            auto& filter = channel.filters[i];
            if (gpio_new_pin_glitch_filter(&config, &filter) != ESP_OK ||
                gpio_glitch_filter_enable(filter) != ESP_OK) {
                ESP_LOGW("encoders", "Cannot enable glitch filter on GPIO %d", pins[i]);
            }
        }
#endif
        channel.phase = phase(REG_READ(GPIO_IN_REG), channel.maskA, channel.maskB);
        if (gpio_set_intr_type(a, GPIO_INTR_ANYEDGE) != ESP_OK ||
            gpio_set_intr_type(b, GPIO_INTR_ANYEDGE) != ESP_OK ||
            gpio_isr_handler_add(a, edge, &channel) != ESP_OK ||
            gpio_isr_handler_add(b, edge, &channel) != ESP_OK) {
            enabled_ = true;
            setEnabled(false);
            return;
        }
    }
    enabled_ = true;
}

std::array<WheelReading, 2> WheelEncoders::sample(uint64_t nowUs, const EncoderConfig& config,
                                                 bool feedback) {
    const uint64_t speedWindowUs = feedback ? 20000 : 50000;
    std::array<WheelReading, 2> readings{};
    if (!enabled_) return readings;
    const int countsPerRev[]{config.leftCountsPerRev, config.rightCountsPerRev};
    const int signs[]{config.invertLeft ? -1 : 1, config.invertRight ? -1 : 1};
    const bool first = speedAtUs_ == 0;
    const auto elapsed = nowUs - speedAtUs_;
    const bool updateSpeed = !first && elapsed >= speedWindowUs;
    const float circumference = config.wheelDiameterMm * .00314159265f;

    for (size_t i = 0; i < readings.size(); ++i) {
        auto& channel = channels_[i];
        const uint32_t ticks = channel.ticks;
        // The aligned 32-bit read is atomic. Unsigned subtraction handles rollover.
        channel.count += static_cast<int32_t>(ticks - channel.lastTicks);
        channel.lastTicks = ticks;
        if (updateSpeed) {
            const float previous = channel.ticksPerSecond;
            channel.ticksPerSecond = static_cast<float>(channel.count - channel.speedOrigin) *
                                    (1000000.f / elapsed);
            // Windowed speeds correspond to their midpoints.
            channel.ticksPerSecondSquared = (channel.ticksPerSecond - previous) *
                                            (2000000.f / (elapsed + previousWindowUs_));
        }
        if (first || updateSpeed) channel.speedOrigin = channel.count;

        auto& reading = readings[i];
        reading.count = static_cast<float>(channel.count) * signs[i];
        reading.rejectedEdges = static_cast<float>(channel.rejectedEdges);
        if (countsPerRev[i] > 0 && circumference > 0) {
            const float metresPerCount = circumference / countsPerRev[i];
            reading.distance = reading.count * metresPerCount;
            reading.speed = channel.ticksPerSecond * signs[i] * metresPerCount;
            reading.acceleration = channel.ticksPerSecondSquared * signs[i] * metresPerCount;
        }
    }
    if (updateSpeed) previousWindowUs_ = elapsed;
    if (first || updateSpeed) speedAtUs_ = nowUs;
    return readings;
}
