#pragma once

namespace board {
    constexpr char version[] = "0.1.12";
    constexpr char dashboardVersion[] = "7\n";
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

    constexpr int sda = 6, scl = 7;
    constexpr int imuAddress = 0x68;
    struct L298NPins { int enable, inA, inB; };
    constexpr L298NPins l298nLeft{10, 2, 8}, l298nRight{5, 21, 0};
    struct EncoderPins { int a, b; };
    constexpr EncoderPins leftEncoder{4, 1}, rightEncoder{3, 20};

    // Arduino Motor Shield Rev3 pin map for the legacy L298P backend.
    struct MotorPins {
        int pwm, direction, brake;
        int currentAdc = -1;
        float ampsPerVolt = 0;  // Include the external divider and calibration.
        float currentZeroV = 0;
    };
    constexpr MotorPins left{3, 0, 5}, right{4, 1, 10};
    constexpr int batteryAdc = -1;  // Optional free ADC1 pin with a protected divider.
    constexpr float batteryVoltsPerVolt = 0;
    constexpr float maxAdcVolts = 2.45f;
}  // namespace board
