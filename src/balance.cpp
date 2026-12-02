#include "balance.h"

bool BalanceMode::activationReady(uint64_t now, bool upright, int confirmationMs) {
    if (state_ != OperatingState::WaitingUpright || !upright) {
        resetActivation();
        return false;
    }
    if (!uprightSince_) uprightSince_ = now;
    return now - uprightSince_ >= uint64_t(confirmationMs) * 1000;
}

void BalanceMode::calibrating() {
    if (latched_ == Fault::None) state_ = OperatingState::Calibrating;
    uprightSince_ = 0;
}

void BalanceMode::waiting() {
    switch (latched_) {
        case Fault::None: state_ = OperatingState::WaitingUpright; break;
        case Fault::Fall:
        case Fault::SideFall: state_ = OperatingState::Fallen; break;
        case Fault::EmergencyStop: state_ = OperatingState::EmergencyStop; break;
        default: state_ = OperatingState::Fault; break;
    }
    uprightSince_ = 0;
}

bool BalanceMode::arm() {
    if (state_ != OperatingState::WaitingUpright) return false;
    automaticAllowed_ = false;
    state_ = OperatingState::Balancing;
    return true;
}

bool BalanceMode::enableDriving() {
    if (state_ != OperatingState::Balancing) return false;
    state_ = OperatingState::Driving;
    return true;
}

void BalanceMode::disableDriving() {
    if (driving()) state_ = OperatingState::Balancing;
}

void BalanceMode::allowAutomatic() {
    if (!armed() && latched_ == Fault::None) {
        automaticAllowed_ = true;
        resetActivation();
    }
}

bool BalanceMode::rearm() {
    if (latched_ == Fault::None) return false;
    latched_ = Fault::None;
    waiting();
    allowAutomatic();
    return true;
}

void BalanceMode::disarm() {
    automaticAllowed_ = false;
    waiting();
}

void BalanceMode::fault(Fault reason) {
    latched_ = reason;
    disarm();
}

Fault SafetySupervisor::check(const SafetyConfig& s, const PIDInput& in, bool pidHealthy,
                              bool motorHealthy, bool timingOk, bool batteryAvailable, float volts,
                              float sideways) const {
    if (!timingOk) return Fault::Timing;
    if (!in.valid) return Fault::Imu;
    if (!pidHealthy) return Fault::PID;
    if (!motorHealthy) return Fault::Motor;
    if (batteryAvailable && s.lowBatteryV > 0 && (!std::isfinite(volts) || volts < s.lowBatteryV)) {
        return Fault::Battery;
    }
    if (std::abs(in.angle) >= s.fallAngle) return Fault::Fall;
    if (std::isfinite(sideways) && std::abs(sideways) >= s.fallAngle) return Fault::SideFall;
    return Fault::None;
}

bool SafetySupervisor::canArm(const SafetyConfig& s, const PIDInput& in, float neutral, float rateLimit) const {
    return in.valid && std::abs(in.angle - neutral) <= s.armAngle && std::abs(in.rate) < rateLimit;
}

bool SafetySupervisor::gravityAllowsArm(const SafetyConfig& s, float pitch, float sideways, float neutral) const {
    return std::abs(pitch - neutral) <= s.armAngle && std::abs(sideways) <= s.armAngle;
}

bool RecoveryWatchdog::timedOut(uint64_t now, const PIDResult& result, float correctionLimit) {
    const bool atLimit = result.saturated || std::abs(result.output) >= correctionLimit - .0001f;
    if (!result.valid || result.fault || !atLimit || !std::isfinite(result.error)) {
        reset();
        return false;
    }
    constexpr float recoveryStep = .5f;
    constexpr uint64_t recoveryTimeUs = 300000;
    if (!since_ || std::signbit(result.error) != std::signbit(error_) ||
        std::abs(error_) - std::abs(result.error) >= recoveryStep) {
        since_ = now;
        error_ = result.error;
    }
    return now - since_ >= recoveryTimeUs;
}

float BalanceController::manualLean(const MotionConfig& config, float forward) {
    // PID error is target minus measured. During a stationary forward lean, the balance mixer
    // must turn that error into positive (forward) wheel travel.
    return -config.balanceSign * config.driveAngle * forward;
}

PIDResult BalanceController::update(IPIDController& pid, PIDInput& in, const MotionConfig& m,
                                    float requestedLean, float dt) {
    const float requested = limit(requestedLean, m.driveAngle);
    // Brake the current lean to zero before ramping in the opposite direction.
    const float target = requested * driveOffset_ < 0 ? 0 : requested;
    const float slew = std::abs(target) > std::abs(driveOffset_) ? m.setpointSlew : m.returnSlew;
    driveOffset_ += limit(target - driveOffset_, slew * dt);
    neutral_ += limit(m.trim - neutral_, m.returnSlew * dt);
    in.setpoint = neutral_ + driveOffset_;
    return pid.update(in, dt);
}

MotorCorrection BalanceController::drive(IMotorDriver& motor, const MotionConfig& m,
                                         const DriveCommand& command, const PIDResult& result) {
    if (!result.valid || result.fault) {
        motor.stop();
        return {};
    }
    const float ceiling = motor.commandLimit();
    const float output = limit(m.balanceSign * result.output, ceiling);
    const float turn = limit(m.steering * command.turn, ceiling - std::abs(output));
    motor.setOutputs(output + turn, output - turn);
    return {output, turn};
}
