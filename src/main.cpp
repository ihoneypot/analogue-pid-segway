#include "application.h"
#include "board.h"
#include "controllers.h"
#include "l298n.h"
#include "web.h"
#include <Arduino.h>

namespace {
Mpu6050 imu;
DigitalPIDController digitalPid;
AnalogPIDController analoguePid;
SimulatedPIDController simulationPid;
L298NMotorDriver motorDriver;
SimulatedMotorDriver simulatedMotor;
SettingsStore storage;
Application app(imu, digitalPid, analoguePid, simulationPid, motorDriver, simulatedMotor, false);
WebService web(app, storage);

bool startWeb() {
    if (!web.begin()) {
        Serial.println("Wi-Fi or HTTP server startup failed.");
        return false;
    }
    Serial.printf("Segway-ESP32 ready at http://192.168.4.1 (network core %d)\n", xPortGetCoreID());
    return true;
}

void runNetwork(void*) {
    if (startWeb()) {
        for (;;) {
            web.poll();
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
    vTaskDelete(nullptr);
}
}

void setup() {
    static_assert(ARDUINO_RUNNING_CORE == board::controlCore);
    Serial.begin(115200);
#if ARDUINO_USB_CDC_ON_BOOT
    const unsigned long serialStart = millis();
    while (!Serial && millis() - serialStart < 1500) delay(10);
#endif
    Settings settings;
    storage.load(settings);
    if (!app.begin(settings)) {
        Serial.println("Control task startup failed. Motor outputs disabled.");
        return;
    }
    Serial.printf("Control task and timer on core %d\n", xPortGetCoreID());
    if constexpr (board::networkCore != board::controlCore) {
        if (xTaskCreatePinnedToCore(runNetwork, "segway-net", 8192, nullptr, 2, nullptr,
                                   board::networkCore) != pdPASS) {
            Serial.println("Network task startup failed.");
        }
    } else {
        startWeb();
    }
    Serial.println("Setupdone");
}

void loop() {
    if constexpr (board::networkCore == board::controlCore) {
        web.poll();
        delay(10);
    } else {
        delay(1000);
    }
}
