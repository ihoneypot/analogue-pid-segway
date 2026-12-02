#include "application.h"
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
}

void setup() {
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
    if (!web.begin()) Serial.println("Wi-Fi or HTTP server startup failed.");
    else Serial.println("Segway-ESP32 ready at http://192.168.4.1");
    Serial.println("Setupdone");
}

void loop() {
    web.poll();
    delay(10);
}
