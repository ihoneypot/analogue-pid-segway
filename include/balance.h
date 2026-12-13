#pragma once
#include "telemetry.h"

struct DriveCommand {
    float forward = 0, turn = 0;
    uint32_t client = 0;
    uint64_t timeUs = 0;
    bool fresh(uint64_t now, int timeoutMs) const {
        return client && now >= timeUs && now - timeUs <= uint64_t(timeoutMs) * 1000;
    }
};

class BalanceMode {
public:
    OperatingState state() const { return state_; }
    Fault latchedFault() const { return latched_; }
    bool armed() const { return state_ == OperatingState::Balancing || state_ == OperatingState::Driving; }
    bool driving() const { return state_ == OperatingState::Driving; }
    bool automaticPending(bool enabled) const { return enabled && automaticAllowed_; }
    bool activationReady(uint64_t now, bool upright, int confirmationMs);
    void resetActivation() { uprightSince_ = 0; }
    void calibrating();
    void waiting();
    bool arm();
    bool enableDriving();
    void disableDriving();
    void allowAutomatic();
    bool rearm();
    void disarm();
    void fault(Fault reason);

private:
    OperatingState state_ = OperatingState::Initialising;
    Fault latched_ = Fault::None;
    uint64_t uprightSince_ = 0;
    bool automaticAllowed_ = true;
};

class SafetySupervisor {
public:
    Fault check(const SafetyConfig&, const PIDInput&, bool pidHealthy, bool motorHealthy,
                bool timingOk, bool batteryAvailable, float volts, float sideways = NAN) const;
    static bool canRearm(Fault active) {
        return active == Fault::None || active == Fault::Fall || active == Fault::SideFall;
    }
    const char* armPoseIssue(const SafetyConfig&, const PIDInput&, float neutral,
                            bool simulated, float gravityPitch, float sideways) const;
    bool canDrive(const SafetyConfig& config, const PIDInput& input) const {
        return input.valid && std::abs(input.angle) < config.recoveryAngle;
    }
};

class RecoveryWatchdog {
public:
    bool timedOut(uint64_t now, const PIDResult&, float correctionLimit);
    void reset() { *this = {}; }
private:
    uint64_t since_ = 0;
    float error_ = 0;
};

struct WheelTarget {
    float speed = NAN, filteredSpeed = NAN, positionError = NAN;
    float lean = 0;
};

class WheelFeedback {
public:
    WheelTarget update(const Settings&, const DriveCommand&, float speed, float position, float dt);
    void reset() { *this = {}; }
private:
    float filtered_ = NAN, anchor_ = NAN, settled_ = 0;
};

struct MotorCorrection { float balance = 0, steering = 0; };

class BalanceController {
public:
    static float manualLean(const MotionConfig&, float forward);
    PIDResult update(IPIDController&, PIDInput&, const MotionConfig&, float requestedLean, float dt,
                     int fallBoostPct = 0);
    MotorCorrection drive(IMotorDriver&, const MotionConfig&, const DriveCommand&, const PIDResult&);
    float driveOffset() const { return driveOffset_; }
    void reset(float angle = 0) { neutral_ = angle; driveOffset_ = 0; }
private:
    float neutral_ = 0, driveOffset_ = 0;
};
