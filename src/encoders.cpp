#include "encoders.h"
#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_intr_alloc.h>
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
constexpr uint64_t speedWindowUs = 50000;

uint8_t IRAM_ATTR phase(uint32_t inputs, uint32_t a, uint32_t b) {
    return ((inputs & a) ? 2 : 0) | ((inputs & b) ? 1 : 0);
}
}

void IRAM_ATTR WheelEncoders::edge(void* arg) {
    auto& channel = *static_cast<Channel*>(arg);
    const uint8_t next = phase(REG_READ(GPIO_IN_REG), channel.maskA, channel.maskB);
    channel.ticks = channel.ticks + steps[(channel.phase << 2) | next];
    channel.phase = next;
}

void WheelEncoders::setEnabled(bool enable) {
    if (enabled_ == enable) return;
    if (!enable) {
        for (auto& channel : channels_) {
            gpio_isr_handler_remove(static_cast<gpio_num_t>(channel.pins.a));
            gpio_isr_handler_remove(static_cast<gpio_num_t>(channel.pins.b));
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

    speedAtUs_ = 0;
    for (auto& channel : channels_) {
        channel.ticks = channel.lastTicks = 0;
        channel.count = channel.speedOrigin = 0;
        channel.ticksPerSecond = NAN;
        channel.phase = phase(REG_READ(GPIO_IN_REG), channel.maskA, channel.maskB);
        const auto a = static_cast<gpio_num_t>(channel.pins.a);
        const auto b = static_cast<gpio_num_t>(channel.pins.b);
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

std::array<WheelReading, 2> WheelEncoders::sample(uint64_t nowUs, const EncoderConfig& config) {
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
        // The aligned 32-bit read is atomic on the C3. Unsigned subtraction handles rollover.
        channel.count += static_cast<int32_t>(ticks - channel.lastTicks);
        channel.lastTicks = ticks;
        if (updateSpeed) {
            channel.ticksPerSecond = static_cast<float>(channel.count - channel.speedOrigin) *
                                    (1000000.f / elapsed);
        }
        if (first || updateSpeed) channel.speedOrigin = channel.count;

        auto& reading = readings[i];
        reading.count = static_cast<float>(channel.count) * signs[i];
        if (countsPerRev[i] > 0 && circumference > 0) {
            const float metresPerCount = circumference / countsPerRev[i];
            reading.distance = reading.count * metresPerCount;
            reading.speed = channel.ticksPerSecond * signs[i] * metresPerCount;
        }
    }
    if (first || updateSpeed) speedAtUs_ = nowUs;
    return readings;
}
