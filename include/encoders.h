#pragma once
#include "board.h"
#include "settings.h"
#include <array>
#include <soc/soc_caps.h>
#if SOC_GPIO_SUPPORT_PIN_GLITCH_FILTER
#include <driver/gpio_filter.h>
#endif

struct WheelReading {
    float count = NAN;
    float speed = NAN;
    float distance = NAN;
    float acceleration = NAN;
    float rejectedEdges = NAN;
};

class WheelEncoders {
public:
    void setEnabled(bool enabled);
    std::array<WheelReading, 2> sample(uint64_t nowUs, const EncoderConfig&, bool feedback);

private:
    struct Channel {
        explicit constexpr Channel(board::EncoderPins pins)
            : pins(pins), maskA(1u << pins.a), maskB(1u << pins.b) {}
        const board::EncoderPins pins;
        const uint32_t maskA, maskB;
        volatile uint32_t ticks = 0;
        volatile uint32_t rejectedEdges = 0;
#if SOC_GPIO_SUPPORT_PIN_GLITCH_FILTER
        std::array<gpio_glitch_filter_handle_t, 2> filters{};
#endif
        uint8_t phase = 0;
        uint32_t lastTicks = 0;
        int64_t count = 0;
        int64_t speedOrigin = 0;
        float ticksPerSecond = NAN, ticksPerSecondSquared = NAN;
    };

    static void edge(void*);
    Channel channels_[2]{Channel{board::leftEncoder}, Channel{board::rightEncoder}};
    uint64_t speedAtUs_ = 0, previousWindowUs_ = 0;
    bool enabled_ = false;
};
