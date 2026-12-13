#pragma once
#include "balance.h"
#include "controllers.h"
#include "encoders.h"
#include "hardware.h"
#include <driver/gptimer.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

enum class Action : uint8_t {
    Arm, Tune, Configure, Reset, ResetIntegral, Calibrate, Zero,
    Save, Load, Defaults, Disturb, RestartWave, TelemetryRate,
    Rearm, AutoBalance, EnableDrive, DisableDrive, CaptureNeutral
};

struct Request {
    Action action;
    uint32_t id, client, expectedRevision;
    Settings settings;
};
struct Receipt { uint32_t id = 0; const char* message = ""; bool ok = false; };
struct Status {
    Settings settings;
    Telemetry sample;
    Receipt receipt;
    const char* motorName = "";
    uint32_t pidCaps = 0, motorCaps = 0;
    bool analogueInstalled = false, batterySensing = false;
};

class Application {
public:
    Application(Mpu6050&, IPIDController& digital, IPIDController& analog,
                IPIDController& simulation, IMotorDriver& physical, IMotorDriver& simulated,
                bool analogueInstalled);
    bool begin(const Settings&);
    bool connect(uint32_t client);
    void disconnect(uint32_t client);
    void drive(uint32_t client, float forward, float turn);
    void stop(bool emergency);
    bool submit(const Request&);
    Status status();
    void finishSave();
    // Unused stack of the control task in bytes, or 0 before the task starts.
    uint32_t stackHeadroom() const;

private:
    static bool tick(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*);
    static void task(void*);
    bool startTimer();
    void run();
    void frame(uint64_t now, float dt, uint64_t dtUs);
    void publish();
    void handle(const Request&, const PIDInput&);
    bool apply(const Settings&);
    bool arm();
    void checkCalibration(const ImuSample&, PIDInput&, uint64_t now);
    void disable();
    void disableDrive();
    void fault(Fault);
    bool online(uint32_t);
    bool simulated() const { return settings_.controller == ControllerKind::Simulation; }
    void collect(const ImuSample&, const Inclination&, const PIDInput&, const PIDResult&,
                 const DriveCommand&);

    Mpu6050& imu_;
    IPIDController* const controllers_[3];
    IMotorDriver& physical_;
    IMotorDriver& simulated_;
    IPIDController* pid_;
    IMotorDriver* motor_;
    const bool analogueInstalled_;
    SensorFusion fusion_;
    ImuCalibration calibration_;
    WheelEncoders encoders_;
    WheelFeedback wheelFeedback_;
    SimulationInput simulation_;
    BalanceController balance_;
    BalanceMode mode_;
    SafetySupervisor safety_;
    RecoveryWatchdog recovery_;
    TaskHandle_t task_ = nullptr;
    gptimer_handle_t timer_ = nullptr;
    Settings settings_{};
    Telemetry sample_;
    Receipt receipt_;
    uint64_t periodUs_ = 5000, auxAt_ = 0, imuRetryAt_ = 0, bootAtUs_ = 0;
    uint32_t missed_ = 0;
    float battery_ = NAN, hz_ = 0;
    bool imuReady_ = false, watchdogReady_ = false;
    bool imuSeen_ = false, bootCalibrated_ = false;
    bool saving_ = false;
    uint32_t driveClient_ = 0;

    portMUX_TYPE lock_ = portMUX_INITIALIZER_UNLOCKED;
    Status shared_;
    Request pending_{};
    DriveCommand incoming_;
    std::array<uint32_t, 4> clients_{};
    bool hasRequest_ = false, stopRequested_ = false, emergency_ = false, saveDone_ = false;
};
