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

const char* SafetySupervisor::armPoseIssue(const SafetyConfig& s, const PIDInput& in, float neutral,
                                          bool simulated, float gravityPitch, float sideways) const {
    if (!in.valid) return "Wait for a valid pitch reading from the IMU.";
    if (!(std::abs(in.angle - neutral) <= s.armAngle)) return "Bring forward/back inclination closer to the neutral angle.";
    if (!simulated) {
        if (!std::isfinite(gravityPitch) || !std::isfinite(sideways)) return "Hold the chassis still for a valid accelerometer reading.";
        if (std::abs(sideways) > s.armAngle) return "Level the chassis side to side.";
        if (std::abs(gravityPitch - neutral) > s.armAngle) return "Bring the accelerometer pitch closer to the neutral angle.";
    }
    if (!(std::abs(in.rate) < (simulated ? 30.f : 5.f))) return "Hold the chassis still to reduce pitch rate.";
    return nullptr;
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

WheelTarget WheelFeedback::update(const Settings& settings, const DriveCommand& drive,
                                  float speed, float position, float dt) {
    const auto& c = settings.speed;
    const auto& hold = settings.hold;
    if (!c.enabled || !std::isfinite(speed)) {
        reset();
        return {};
    }
    if (!std::isfinite(filtered_)) filtered_ = speed;
    else filtered_ += dt / (.05f + dt) * (speed - filtered_);
    WheelTarget target;
    target.filteredSpeed = filtered_;
    target.speed = limit(drive.forward) * c.maxSpeed;
    // Forget the old location while driving or turning. Allow the wheels to
    // settle before capturing a fresh location, including after a timeout.
    if (!hold.enabled || drive.forward != 0 || drive.turn != 0 || !std::isfinite(position)) {
        anchor_ = NAN;
        settled_ = 0;
    } else {
        if (!std::isfinite(anchor_)) {
            settled_ = std::abs(filtered_) < .03f ? settled_ + dt : 0;
            if (settled_ >= .15f) anchor_ = position;
        }
        if (std::isfinite(anchor_)) {
            const float error = anchor_ - position;
            if (std::abs(error) > .20f) {
                // A large displacement is a new stop, not a return journey.
                anchor_ = NAN;
                settled_ = 0;
            } else {
                target.positionError = error;
                const float correction = error - limit(error, .003f);
                target.speed = limit(hold.gain * correction, std::min(c.maxSpeed, hold.maxSpeed));
            }
        }
    }
    // Wheel travel is positive forward. Pitch direction is a sensor convention,
    // independent of which bridge input happens to move a wheel forward.
    target.lean = c.forwardPitchSign * limit(c.gain * (target.speed - filtered_), c.maxLean);
    return target;
}

float BalanceController::manualLean(const MotionConfig& config, float forward) {
    // PID error is target minus measured. During a stationary forward lean, the balance mixer
    // must turn that error into positive (forward) wheel travel.
    return -config.balanceSign * config.driveAngle * forward;
}

PIDResult BalanceController::update(IPIDController& pid, PIDInput& in, const MotionConfig& m,
                                    float requestedLean, float dt, int fallBoostPct) {
    const float requested = limit(requestedLean, m.driveAngle);
    // Brake the current lean to zero before ramping in the opposite direction.
    const float target = requested * driveOffset_ < 0 ? 0 : requested;
    const float slew = std::abs(target) > std::abs(driveOffset_) ? m.setpointSlew : m.returnSlew;
    driveOffset_ += limit(target - driveOffset_, slew * dt);
    neutral_ += limit(m.trim - neutral_, m.returnSlew * dt);
    in.setpoint = neutral_ + driveOffset_;
    // Only help a catch when pitch is moving away from both the physical
    // neutral and the requested angle. Fade in across the first half degree
    // and 2–10 degrees/s so a noisy rate near rest cannot switch the gain.
    in.fallBoostFraction = 0;
    const float tilt = in.angle - neutral_;
    if (fallBoostPct > 0 && tilt * in.rate > 0 && (in.angle - in.setpoint) * in.rate > 0) {
        const float angleWeight = std::min(1.f, std::abs(tilt) / .5f);
        const float rateWeight = std::clamp((std::abs(in.rate) - 2.f) / 8.f, 0.f, 1.f);
        in.fallBoostFraction = fallBoostPct * .01f * angleWeight * rateWeight;
    }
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
