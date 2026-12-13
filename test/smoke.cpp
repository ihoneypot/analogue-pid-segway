#include "balance.h"
#include "hardware.h"
#include "l298n.h"
#include "controllers.h"
#include "websocket_output.h"
#include <cassert>
#include <string>

namespace {
class TestMotor final : public IMotorDriver {
public:
    bool begin() override { return true; }
    bool configure(const MotorConfig&, int) override { return true; }
    void setOutputs(float left, float right) override {
        sample.command[0] = left;
        sample.command[1] = right;
    }
    void setEnabled(bool enabled) override { if (!enabled) stop(); }
    void stop() override { sample = {}; }
    void brake() override { stop(); }
    MotorTelemetry telemetry() const override { return sample; }
    uint32_t capabilities() const override { return 0; }
    bool healthy() const override { return true; }
    const char* name() const override { return "test"; }
    float commandLimit() const override { return .6f; }
    MotorTelemetry sample;
};

void motionAwareFusion() {
    ImuSample level{{0, 0, 1.115f}, {}, true};
    ImuConfig c;
    ImuCalibration calibration;
    calibration.start(CalibrationMode::Level);
    assert(calibration.sample(level, 2, c) == 0);
    assert(calibration.sample(level, 2, c) == 1);
    SensorFusion fusion;
    auto tilt = fusion.update(level, c, .005f, false);
    assert(tilt.valid && std::abs(tilt.accelNorm - 1) < .001f);
    auto moving = level;
    moving.accel[0] = .17f;
    moving.gyro[1] = 30;
    for (int i = 0; i < 40; ++i) tilt = fusion.update(moving, c, .005f, true);
    assert(tilt.accel > 9 && tilt.accelWeight < .1f && tilt.angle < -5.2f);
    assert(std::abs(tilt.integrated + 6.f) < .01f);
    for (int i = 0; i < 200; ++i) tilt = fusion.update(level, c, .005f, false);
    assert(tilt.accelWeight == 1 && std::abs(tilt.angle) < .02f);
    assert(!fusion.update({}, c, .005f, true).valid);
    assert(fusion.update(level, c, .005f, false).angle == 0);
}

void speedFeedback() {
    Settings s;
    WheelFeedback loop;
    assert(!std::isfinite(loop.update(s, {1}, 0, 0, .005f).speed));
    s.speed.enabled = true;
    assert(!validSettings(s));
    s.encoders = {true, true, false, 1320, 1320, 68};
    assert(validSettings(s));
    for (int sign : {1, -1}) {
        s.speed.forwardPitchSign = sign;
        loop.reset();
        auto stop = loop.update(s, {}, .2f, 0, .005f);
        assert(stop.speed == 0 && stop.lean * sign < 0);
        loop.reset();
        auto drive = loop.update(s, {1}, 0, 0, .005f);
        assert(drive.speed == .25f && drive.lean * sign > 0);
        loop.reset();
        assert(loop.update(s, {}, -2, 0, .005f).lean == sign * s.speed.maxLean);
        assert(loop.update(s, {}, NAN, 0, .005f).lean == 0);
        assert(loop.update(s, {}, 0, 0, .005f).lean == 0);
    }
}

void positionHold() {
    Settings s;
    s.hold.enabled = true;
    assert(!validSettings(s));
    s.speed.enabled = true;
    s.encoders = {true, true, false, 1320, 1320, 68};
    assert(validSettings(s));
    WheelFeedback loop;
    const auto stopAt = [&](float location) {
        for (int i = 0; i < 40; ++i) loop.update(s, {}, 0, location, .005f);
    };
    stopAt(2);
    assert(loop.update(s, {}, 0, 2.002f, .005f).speed == 0);
    assert(loop.update(s, {}, 0, 2.1f, .005f).speed == -s.hold.maxSpeed);
    assert(loop.update(s, {}, 0, 1.9f, .005f).speed == s.hold.maxSpeed);
    assert(!std::isfinite(loop.update(s, {0, 1}, 0, 2, .005f).positionError));
    assert(loop.update(s, {1}, 0, 2.1f, .005f).speed == s.speed.maxSpeed);
    assert(!std::isfinite(loop.update(s, {}, 0, 2.1f, .005f).positionError));
    stopAt(2.1f);
    assert(loop.update(s, {}, 0, 2.1f, .005f).positionError == 0);
    assert(!std::isfinite(loop.update(s, {}, 0, 3, .005f).positionError));
    stopAt(3);
    loop.reset();
    assert(!std::isfinite(loop.update(s, {}, 0, 3, .005f).positionError));
}

void softBreakaway() {
    MotorChannelConfig c{1, .2f, .65f, false};
    assert(compensatedDuty(c, .03f, false, 0) == 0);
    const float first = compensatedDuty(c, .047f, false, 0);
    const float middle = compensatedDuty(c, .047f, true, 7500);
    const float held = compensatedDuty(c, .047f, true, 15000);
    assert(compensatedDuty(c, .047f, true, 30000, 60) == middle);
    assert(compensatedDuty(c, .047f, true, 60000, 60) == held);
    assert(.047f <= first && first < .08f && first < middle && middle < held);
    assert(held > .20f && held < .22f);
    assert(compensatedDuty(c, .047f, false, 90000) == first);
    assert(compensatedDuty(c, .55f, false, 0) == .55f);
    assert(compensatedDuty(c, 0, true, 100000) == 0);
    for (float minimum : {0.f, .05f, .2f, .5f}) {
        c.minimum = minimum;
        for (int step = 0; step <= 1000; ++step) {
            const float m = step * .001f;
            const float duty = compensatedDuty(c, m, true, 30000);
            assert(std::isfinite(duty) && duty >= 0 && duty <= c.maximum);
        }
    }
}

void fallingTilt() {
    Settings s;
    assert(s.motorRampMs == 15 && s.fallBoostPct == 15 && validSettings(s));
    s.motorRampMs = 0;
    assert(!validSettings(s));
    s.motorRampMs = 60;
    s.fallBoostPct = 26;
    assert(!validSettings(s));
    s.fallBoostPct = 0;
    assert(validSettings(s));

    DigitalPIDController pid;
    PIDConfig config;
    config.kp = .07f;
    config.d = false;
    config.outputLimit = .60f;
    assert(pid.begin() && pid.configure(config));
    pid.setEnabled(true);
    BalanceController balance;
    MotionConfig motion;
    motion.trim = 1;
    for (float sign : {-1.f, 1.f}) {
        balance.reset(motion.trim);
        PIDInput in{0, motion.trim + sign, sign * 12, 0, true};
        const auto falling = balance.update(pid, in, motion, 0, .005f, 15);
        assert(std::abs(falling.output + sign * .0805f) < 1e-6f);
        assert(std::abs(pid.telemetry().fallBoost + sign * .0105f) < 1e-6f);
        balance.update(pid, in, motion, 0, .005f, 0);
        assert(pid.telemetry().fallBoost == 0);
        in.rate = -sign * 12;
        balance.update(pid, in, motion, 0, .005f, 15);
        assert(pid.telemetry().fallBoost == 0);
        in.rate = sign;
        balance.update(pid, in, motion, 0, .005f, 15);
        assert(pid.telemetry().fallBoost == 0);
        in.rate = sign * 12;
        balance.update(pid, in, motion, sign * 2, .1f, 15);
        assert(pid.telemetry().fallBoost == 0); // moving toward the speed target
        in.angle = motion.trim + sign * 8;
        const auto limited = balance.update(pid, in, motion, 0, .1f, 15);
        assert(pid.telemetry().fallBoost == -sign * .05f);
        assert(limited.saturated && limited.output == -sign * .60f);
    }
}

void telemetrySendRate() {
    TelemetrySendRate rate;
    rate.completed(1000);
    assert(std::isnan(rate.hz));
    for (unsigned i = 1; i <= 25; ++i) rate.completed(1000 + i * 40000);
    assert(rate.hz == 25);
    // One 280 ms gap and eighteen ordinary intervals in a one-second window.
    rate.completed(1281000);
    for (unsigned i = 1; i <= 18; ++i) rate.completed(1281000 + i * 40000);
    assert(rate.hz == 19);
    rate.completed(4001000);
    assert(rate.hz == .5f);
}

void partialWebSocketWrites() {
    WebSocketOutput out;
    std::string config(5233, 'x');
    assert(out.push(1, config.data(), config.size(), 0));
    assert(!out.advance(1, 100)); // Interrupted in the header.
    assert(out.push(1, "ack", 3, 110));
    assert(!out.push(1, config.data(), config.size(), 120));
    assert(out.data()[0] == 126 && out.data()[1] == 20 && out.data()[2] == 113);
    assert(!out.advance(352, 200));
    assert(out.remaining() == 5237 - 353);
    assert(!out.stalled(3000199) && out.stalled(3000200));
    assert(out.advance(out.remaining(), 300));
    assert(out.remaining() == 5 && !std::memcmp(out.data(), "\x81\x03" "ack", 5));
    assert(out.advance(5, 400) && out.empty());
    for (int i = 0; i < 4; ++i) assert(out.push(10, nullptr, 0, 500));
    assert(!out.push(10, nullptr, 0, 600));
    for (int i = 0; i < 4; ++i) assert(out.advance(2, 700));
    assert(out.empty());
}

void autonomousBalance() {
    BalanceMode mode;
    assert(mode.state() == OperatingState::Initialising);
    mode.calibrating();
    assert(!mode.activationReady(1000000, true, 500) && !mode.arm());
    mode.waiting();
    assert(!mode.automaticPending(false) && !mode.enableDriving());
    assert(!mode.activationReady(1500000, false, 500));
    assert(!mode.activationReady(2000000, true, 500));
    assert(!mode.activationReady(2400000, false, 500));
    assert(!mode.activationReady(2500000, true, 750));
    assert(!mode.activationReady(3000000, true, 750));
    assert(mode.activationReady(3250000, true, 750));
    assert(mode.arm() && mode.state() == OperatingState::Balancing);

    DigitalPIDController pid;
    PIDConfig pidConfig;
    pidConfig.kp = .05f;
    pidConfig.ki = .1f;
    assert(pid.begin() && pid.configure(pidConfig));
    pid.setEnabled(true);
    BalanceController balance;
    MotionConfig motion;
    motion.trim = 1;
    motion.setpointSlew = 20;
    motion.returnSlew = 10;
    balance.reset(motion.trim);
    PIDInput measured{0, 0, 0, 0, true};
    TestMotor motor;
    const auto neutralPid = balance.update(pid, measured, motion, 0, .05f);
    auto correction = balance.drive(motor, motion, {}, neutralPid);
    assert(correction.balance > 0 && correction.steering == 0);
    assert(motor.sample.command[0] == motor.sample.command[1]);

    const DriveCommand forward{1, 1, 11, 3100000};
    const DriveCommand centred{0, 0, 11, 3450000};
    assert(forward.fresh(3400000, 400) && !forward.fresh(3500001, 400));
    assert(centred.fresh(3500001, 400));
    assert(mode.enableDriving());
    balance.update(pid, measured, motion, motion.driveAngle, .05f);
    assert(mode.state() == OperatingState::Driving && balance.driveOffset() == 1);
    const float integral = pid.telemetry().integral;
    balance.update(pid, measured, motion, 0, .05f);
    assert(mode.driving() && mode.armed()); // Joystick release keeps manual mode enabled.
    assert(balance.driveOffset() == .5f && pid.telemetry().integral > integral);
    mode.disableDriving();
    balance.update(pid, measured, motion, 0, .05f);
    assert(mode.state() == OperatingState::Balancing && measured.setpoint == motion.trim);

    correction = balance.drive(motor, motion, forward, {0, .75f, false, true, false});
    assert(correction.balance == .6f && correction.steering == 0);
    assert(motor.sample.command[0] == .6f && motor.sample.command[1] == .6f);
    for (const auto fault : {Fault::Fall, Fault::Imu, Fault::EmergencyStop}) {
        mode.fault(fault);
        assert(!mode.armed() && mode.latchedFault() == fault);
        assert(!mode.activationReady(9000000, true, 500) && !mode.arm() && !mode.enableDriving());
        mode.allowAutomatic();
        assert(!mode.automaticPending(true));
        assert(mode.rearm() && mode.state() == OperatingState::WaitingUpright && !mode.armed());
        assert(!mode.activationReady(9500000, true, 500));
        assert(mode.activationReady(10000000, true, 500));
        assert(mode.arm());
    }
    BalanceMode disarmedBeforeBoot;
    disarmedBeforeBoot.disarm();
    assert(!disarmedBeforeBoot.automaticPending(true));
    disarmedBeforeBoot.allowAutomatic();
    assert(disarmedBeforeBoot.automaticPending(true));
}
}

int main() {
    motionAwareFusion();
    speedFeedback();
    positionHold();
    softBreakaway();
    fallingTilt();
    telemetrySendRate();
    partialWebSocketWrites();
    autonomousBalance();
    DigitalPIDController pid;
    PIDConfig config;
    config.kp = .1f;
    config.ki = .25f;
    config.d = false;
    config.outputLimit = .2f;
    assert(pid.begin() && pid.configure(config));
    pid.setEnabled(true);
    const PIDInput input{0, 10, 0, 5000, true};
    for (int i = 0; i < 10; ++i) {
        const auto output = pid.update(input, .005f);
        assert(output.valid && output.saturated && output.output == -.2f);
        assert(pid.telemetry().integral == 0);
    }
    pid.setEnabled(false);
    assert(!pid.update(input, .005f).valid);

    SafetySupervisor safety;
    const SafetyConfig limits;
    assert(safety.armPoseIssue(limits, input, 0, true, NAN, NAN));
    assert(limits.armAngle == 3 && limits.armConfirmMs == 500);
    const PIDInput nearNeutral{0, 1, 0, 0, true};
    assert(!safety.armPoseIssue(limits, nearNeutral, 1, false, 1, -3));
    assert(safety.armPoseIssue(limits, nearNeutral, 1, false, 1, 4));
    assert(safety.armPoseIssue(limits, nearNeutral, 1, false, 1, NAN));
    assert(safety.armPoseIssue(limits, nearNeutral, 1, false, 4.1f, 0));
    const PIDInput moving{0, 1, 5, 0, true};
    assert(safety.armPoseIssue(limits, moving, 1, false, 1, 0));
    assert(!safety.armPoseIssue(limits, moving, 1, true, NAN, NAN));
    const PIDInput exactlyAtActivationAngle{0, 4, 0, 0, true};
    const PIDInput beyondActivationAngle{0, 4.1f, 0, 0, true};
    assert(!safety.armPoseIssue(limits, exactlyAtActivationAngle, 1, false, 1, 0));
    assert(safety.armPoseIssue(limits, beyondActivationAngle, 1, false, 1, 0));
    assert(safety.check(limits, beyondActivationAngle, true, true, true, false, NAN) == Fault::None);
    assert(limits.recoveryAngle == 10 && limits.fallAngle == 12);
    const PIDInput atRecoveryAngle{0, 10, 0, 0, true};
    assert(!safety.canDrive(limits, atRecoveryAngle));
    assert(safety.check(limits, atRecoveryAngle, true, true, true, false, NAN) == Fault::None);
    assert(safety.check(limits, {0, 12, 0, 0, true}, true, true, true, false, NAN) == Fault::Fall);
    assert(safety.check(limits, {0, -12, 0, 0, true}, true, true, true, false, NAN) == Fault::Fall);
    SensorFusion fusion;
    const auto rolled = fusion.update({{0, .5f, .8660254f}, {}, true}, {}, .005f, true);
    assert(rolled.valid && rolled.sideways > limits.fallAngle);
    const PIDInput levelPitch{0, rolled.angle, rolled.rate, 0, true};
    assert(safety.armPoseIssue(limits, levelPitch, 0, false, rolled.accel, rolled.sideways));
    assert(safety.check(limits, levelPitch, true, true, true, false, NAN) == Fault::None);
    assert(SafetySupervisor::canRearm(Fault::Fall));
    assert(!SafetySupervisor::canRearm(Fault::Imu) && !SafetySupervisor::canRearm(Fault::Motor));
    assert(safety.check(limits, {0, 30, 0, 0, true}, true, false, true, false, NAN) == Fault::Motor);

    RecoveryWatchdog recovery;
    PIDResult atLimit{5, .55f, true, true, false};
    assert(!recovery.timedOut(100000, atLimit, .55f));
    assert(!recovery.timedOut(399999, atLimit, .55f));
    assert(recovery.timedOut(400000, atLimit, .55f));
    recovery.reset();
    assert(!recovery.timedOut(500000, atLimit, .55f));
    atLimit.error = 4.4f;
    assert(!recovery.timedOut(780000, atLimit, .55f));
    assert(!recovery.timedOut(810000, atLimit, .55f));
    atLimit.saturated = false;
    atLimit.output = .2f;
    assert(!recovery.timedOut(1200000, atLimit, .55f));

    MotionConfig motion;
    for (const int polarity : {-1, 1}) {
        motion.balanceSign = polarity;
        const float forwardLean = BalanceController::manualLean(motion, 1);
        assert(forwardLean == -polarity * motion.driveAngle);
        // A nose-forward error at neutral must produce forward wheel travel with either pitch convention.
        BalanceController balance;
        TestMotor motor;
        const DriveCommand stickCentred;
        assert(balance.drive(motor, motion, stickCentred, {-forwardLean, -.05f * forwardLean,
            false, true, false}).balance > 0);
        assert(BalanceController::manualLean(motion, -1) == -forwardLean);
        assert(BalanceController::manualLean(motion, 0) == 0);
        balance.drive(motor, motion, {0, 1, 1, 0}, {0, 0, false, true, false});
        assert(motor.sample.command[0] > 0 && motor.sample.command[1] < 0);
    }

    SimulationInput simulated;
    SimulationConfig wave;
    wave.waveform = Waveform::Step;
    wave.frequency = 1;
    assert(simulated.sample(wave, .05f, 0, 0).angle == 0);
    for (unsigned i = 0; i < 20; ++i) simulated.sample(wave, .05f, 0, 50000 * i);
    assert(simulated.sample(wave, .05f, 0, 1100000).angle == wave.amplitude);

    VoltageMap scale{{0, 3.3f}, 1.65f, .05f, 0, true};
    bool clipped = false;
    float angle;
    assert(scale.valid() && scale.decode(scale.encode(12, clipped), angle));
    assert(!clipped && std::abs(angle - 12) < .001f);
    scale.encode(100, clipped);
    assert(clipped);
}
