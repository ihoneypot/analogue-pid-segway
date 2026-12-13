#pragma once
#include <cstddef>

namespace board {
    constexpr char version[] = "0.1.31";
    constexpr char dashboardVersion[] = "21\n";
    #ifndef SEGWAY_AP_SSID
    #define SEGWAY_AP_SSID "Segway-ESP32"
    #endif
    constexpr char ssid[] = SEGWAY_AP_SSID;
    static_assert(sizeof(ssid) >= 2 && sizeof(ssid) <= 33);
    #ifndef SEGWAY_AP_PASSWORD
    #define SEGWAY_AP_PASSWORD "1234567890"
    #endif
    constexpr char password[] = SEGWAY_AP_PASSWORD;
    static_assert(sizeof(password) >= 9 && sizeof(password) <= 64);

    struct L298NPins { int enable, inA, inB; };
    struct EncoderPins { int a, b; };
    constexpr int networkCore = 0;
    constexpr int imuAddress = 0x68;
#if defined(ARDUINO_ESP32_DEV)
    constexpr int controlCore = 1;
    constexpr int sda = 21, scl = 22;
    // GPIO 25 and 26 are reserved for the DevKit's built-in DAC outputs.
    constexpr L298NPins l298nLeft{4, 32, 27}, l298nRight{23, 18, 19};
    constexpr EncoderPins leftEncoder{13, 14}, rightEncoder{16, 17};
#else
    constexpr int controlCore = 0;
    constexpr int sda = 6, scl = 7;
    constexpr L298NPins l298nLeft{10, 2, 8}, l298nRight{5, 21, 0};
    constexpr EncoderPins leftEncoder{4, 1}, rightEncoder{3, 20};
#endif
    static_assert(leftEncoder.a < 32 && leftEncoder.b < 32 &&
                  rightEncoder.a < 32 && rightEncoder.b < 32);

    // Each GPIO drives or reads one signal. The legacy L298P map below is not
    // included because it reuses the L298N pins and is never instantiated.
    constexpr int usedPins[]{
        sda, scl,
        l298nLeft.enable, l298nLeft.inA, l298nLeft.inB,
        l298nRight.enable, l298nRight.inA, l298nRight.inB,
        leftEncoder.a, leftEncoder.b, rightEncoder.a, rightEncoder.b,
    };
    constexpr bool pinsUnique() {
        for (size_t i = 0; i < sizeof usedPins / sizeof usedPins[0]; ++i) {
            for (size_t j = i + 1; j < sizeof usedPins / sizeof usedPins[0]; ++j) {
                if (usedPins[i] == usedPins[j]) return false;
            }
        }
        return true;
    }
    static_assert(pinsUnique(), "A GPIO is assigned to more than one signal");

    // Arduino Motor Shield Rev3 pin map for the legacy L298P backend.
    struct MotorPins {
        int pwm, direction, brake;
        int currentAdc = -1;
        float ampsPerVolt = 0;  // Include the external divider and calibration.
        float currentZeroV = 0;
    };
#if defined(ARDUINO_ESP32_DEV)
    constexpr MotorPins left{4, 32, 27}, right{23, 18, 19};
#else
    constexpr MotorPins left{3, 0, 5}, right{4, 1, 10};
#endif
    constexpr int batteryAdc = -1;  // Optional free ADC1 pin with a protected divider.
    constexpr float batteryVoltsPerVolt = 0;
    constexpr float maxAdcVolts = 2.45f;
}  // namespace board
