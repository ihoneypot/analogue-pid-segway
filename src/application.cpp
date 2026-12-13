#include "application.h"
#include "board.h"
#include <esp_attr.h>
#include <esp_system.h>
#include <esp_task_wdt.h>

Application::Application(Mpu6050& imu, IPIDController& digital, IPIDController& analog,
                         IPIDController& simulation, IMotorDriver& physical,
                         IMotorDriver& simulated, bool analogueInstalled)
    : imu_(imu), controllers_{&digital, &analog, &simulation}, physical_(physical),
      simulated_(simulated), pid_(&digital), motor_(&physical), analogueInstalled_(analogueInstalled) {}

bool Application::begin(const Settings& initial) {
    physical_.begin();
    // The timer and GPIO interrupt service are allocated on the calling core.
    if (xPortGetCoreID() != board::controlCore) return false;
    simulated_.begin();
    pid_->begin();
    pid_->configure(settings_.digital);

    const esp_task_wdt_config_t watchdog{500, 0, true};
    auto result = esp_task_wdt_reconfigure(&watchdog);
    if (result == ESP_ERR_INVALID_STATE) result = esp_task_wdt_init(&watchdog);
    watchdogReady_ = result == ESP_OK;

    gptimer_config_t timerConfig{};
    timerConfig.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    timerConfig.direction = GPTIMER_COUNT_UP;
    timerConfig.resolution_hz = 1000000;
    timerConfig.intr_priority = 1;
    gptimer_event_callbacks_t callbacks{tick};
    if (gptimer_new_timer(&timerConfig, &timer_) != ESP_OK ||
        gptimer_register_event_callbacks(timer_, &callbacks, this) != ESP_OK ||
        gptimer_enable(timer_) != ESP_OK) return false;
    const int requestedRate = initial.controlHz;
    imuReady_ = imu_.begin(requestedRate);
    if (!apply(initial)) {
        imuReady_ = imu_.begin(settings_.controlHz);
        sample_.revision = 1;
    }
    bootAtUs_ = esp_timer_get_time();
    switch (esp_reset_reason()) {
        case ESP_RST_TASK_WDT:
        case ESP_RST_INT_WDT:
        case ESP_RST_WDT:
        case ESP_RST_PANIC:
        case ESP_RST_BROWNOUT: fault(Fault::Timing); break;
        default: break;
    }
    if (simulated() && mode_.state() == OperatingState::Initialising) mode_.waiting();
    publish();
    if (xTaskCreatePinnedToCore(task, "balance", 6144, this, 19, &task_,
                               board::controlCore) != pdPASS) return false;
    return startTimer();
}

bool IRAM_ATTR Application::tick(gptimer_handle_t, const gptimer_alarm_event_data_t*, void* arg) {
    auto& app = *static_cast<Application*>(arg);
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(app.task_, &woken);
    return woken == pdTRUE;
}
void Application::task(void* arg) { static_cast<Application*>(arg)->run(); }

bool Application::startTimer() {
    gptimer_alarm_config_t alarm{};
    alarm.alarm_count = periodUs_;
    alarm.flags.auto_reload_on_alarm = true;
    return gptimer_set_raw_count(timer_, 0) == ESP_OK &&
        gptimer_set_alarm_action(timer_, &alarm) == ESP_OK &&
        gptimer_start(timer_) == ESP_OK;
}

void Application::run() {
    watchdogReady_ = watchdogReady_ && esp_task_wdt_add(nullptr) == ESP_OK;
    uint64_t previous = 0;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        const uint64_t now = esp_timer_get_time();
        const uint64_t dtUs = previous ? now - previous : periodUs_;
        previous = now;
        const uint64_t oldPeriod = periodUs_;
        frame(now, std::clamp(static_cast<float>(dtUs) * 1e-6f, .0001f, .05f), dtUs);
        if (watchdogReady_) esp_task_wdt_reset();
        if (oldPeriod != periodUs_) {
            const bool stopped = gptimer_stop(timer_) == ESP_OK;
            ulTaskNotifyTake(pdTRUE, 0);
            previous = 0;
            if (!stopped || !startTimer()) {
                fault(Fault::Timing);
                publish();
            }
        }
    }
}

bool Application::connect(uint32_t client) {
    portENTER_CRITICAL(&lock_);
    const auto slot = std::find(clients_.begin(), clients_.end(), 0);
    const bool connected = slot != clients_.end();
    if (connected) *slot = client;
    portEXIT_CRITICAL(&lock_);
    return connected;
}

void Application::disconnect(uint32_t client) {
    portENTER_CRITICAL(&lock_);
    for (auto& slot : clients_) if (slot == client) slot = 0;
    if (incoming_.client == client) incoming_ = {};
    portEXIT_CRITICAL(&lock_);
}

bool Application::online(uint32_t client) {
    portENTER_CRITICAL(&lock_);
    const bool connected = client && std::find(clients_.begin(), clients_.end(), client) != clients_.end();
    portEXIT_CRITICAL(&lock_);
    return connected;
}

void Application::drive(uint32_t client, float forward, float turn) {
    const uint64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&lock_);
    if (client && shared_.sample.state == OperatingState::Driving &&
        shared_.sample.owner == client && !stopRequested_ &&
        incoming_.client == client && incoming_.fresh(now, shared_.settings.safety.commandTimeoutMs)) {
        incoming_ = {limit(forward), limit(turn), client, now};
    }
    portEXIT_CRITICAL(&lock_);
}

void Application::stop(bool emergency) {
    portENTER_CRITICAL(&lock_);
    stopRequested_ = true;
    emergency_ |= emergency;
    incoming_ = {};
    portEXIT_CRITICAL(&lock_);
}

bool Application::submit(const Request& request) {
    portENTER_CRITICAL(&lock_);
    const bool available = !hasRequest_;
    if (available) {
        pending_ = request;
        hasRequest_ = true;
    }
    portEXIT_CRITICAL(&lock_);
    return available;
}

uint32_t Application::stackHeadroom() const {
    return task_ ? uxTaskGetStackHighWaterMark(task_) : 0;
}

void Application::finishSave() {
    portENTER_CRITICAL(&lock_);
    saveDone_ = true;
    portEXIT_CRITICAL(&lock_);
}

Status Application::status() {
    portENTER_CRITICAL(&lock_);
    const Status snapshot = shared_;
    portEXIT_CRITICAL(&lock_);
    return snapshot;
}

void Application::publish() {
    sample_.state = mode_.state();
    sample_.armed = mode_.armed();
    sample_.autoPending = !simulated() && mode_.automaticPending(settings_.safety.autoBalance);
    sample_.owner = driveClient_;
    sample_.calibrating = calibration_.active();
    sample_.maintenance = saving_;
    const Status state{settings_, sample_, receipt_, motor_->name(), pid_->capabilities(),
                       motor_->capabilities(), analogueInstalled_, batterySenseAvailable()};
    portENTER_CRITICAL(&lock_);
    shared_ = state;
    portEXIT_CRITICAL(&lock_);
}

void Application::disable() {
    motor_->setEnabled(false);
    pid_->setEnabled(false);
    if (mode_.armed()) pid_->reset();
    mode_.disarm();
    calibration_.cancel();
    balance_.reset(settings_.motion.trim);
    wheelFeedback_.reset();
    recovery_.reset();
    disableDrive();
}

void Application::disableDrive() {
    mode_.disableDriving();
    driveClient_ = 0;
    portENTER_CRITICAL(&lock_);
    incoming_ = {};
    portEXIT_CRITICAL(&lock_);
}

void Application::fault(Fault reason) {
    disable();
    mode_.fault(reason);
}

bool Application::arm() {
    if (!mode_.arm()) return false;
    pid_->reset();
    pid_->setEnabled(true);
    if (!pid_->healthy()) {
        fault(Fault::PID);
        return false;
    }
    motor_->setEnabled(true);
    if (!motor_->healthy()) {
        fault(Fault::Motor);
        return false;
    }
    balance_.reset(settings_.motion.trim);
    wheelFeedback_.reset();
    return true;
}

bool Application::apply(const Settings& next) {
    if (!validSettings(next) || (next.controller == ControllerKind::Analog && !analogueInstalled_)) {
        return false;
    }
    auto* candidate = controllers_[static_cast<size_t>(next.controller)];
    const bool changed = candidate != pid_;
    auto* driver = next.controller == ControllerKind::Simulation ? &simulated_ : &physical_;
    if (changed && !candidate->begin()) return false;
    if (!mode_.armed() && !driver->configure(next.motor, next.motorRampMs)) return false;
    PIDConfig effective = next.pid();
    effective.outputLimit = std::min(effective.outputLimit, driver->commandLimit());
    if (!candidate->configure(effective)) {
        if (changed) candidate->setEnabled(false);
        return false;
    }

    if (changed) {
        if (mode_.state() != OperatingState::Initialising) disable();
        else pid_->setEnabled(false);
        pid_ = candidate;
        motor_ = driver;
        pid_->reset();
        simulation_.reset();
    }
    if (!mode_.armed()) {
        mode_.resetActivation();
        fusion_.reset();
        if (imuReady_ && next.controlHz != settings_.controlHz) imuReady_ = imu_.setRate(next.controlHz);
        if (next.simulation.waveform != settings_.simulation.waveform) simulation_.reset();
    }
    if (!settings_.safety.autoBalance && next.safety.autoBalance) mode_.allowAutomatic();
    settings_ = next;
    encoders_.setEnabled(settings_.encoders.enabled && !simulated());
    if (simulated() && mode_.state() == OperatingState::Initialising) mode_.waiting();
    periodUs_ = 1000000u / settings_.controlHz;
    ++sample_.revision;
    return true;
}

void Application::handle(const Request& req, const PIDInput& measured) {
    receipt_ = {req.id, "Applied", true};
    const auto reject = [&](const char* message) { receipt_ = {req.id, message, false}; };
    if (!online(req.client)) return reject("Client disconnected");
    if (saving_) return reject("Configuration write in progress");
    if (req.expectedRevision != sample_.revision) return reject("Configuration changed. Reapply your changes.");

    // Older dashboards send Arm for the recovery button. Clearing a latch only enters standby.
    const auto action = req.action == Action::Arm && mode_.latchedFault() != Fault::None ?
        Action::Rearm : req.action;
    switch (action) {
        case Action::Arm:
            if (!sample_.canArm) return reject(sample_.armHint[0] ? sample_.armHint :
                "Wait for standby and hold the chassis upright and still.");
            if (!arm()) return reject("PID or motor enable failed");
            receipt_.message = "Armed";
            break;
        case Action::Rearm:
            if (!sample_.canRearm || !mode_.rearm()) return reject("Restore valid sensor readings and clear the hardware fault before rearming");
            receipt_.message = "Rearmed with motors off. Hold upright to start balancing";
            break;
        case Action::AutoBalance:
            settings_.safety.autoBalance = req.settings.safety.autoBalance;
            if (settings_.safety.autoBalance) mode_.allowAutomatic();
            else mode_.resetActivation();
            ++sample_.revision;
            receipt_.message = settings_.safety.autoBalance ? "Automatic activation on" : "Automatic activation off";
            break;
        case Action::EnableDrive:
            if (!sample_.canDrive || !mode_.enableDriving()) return reject("Wait for autonomous balance within the recovery angle");
            driveClient_ = req.client;
            portENTER_CRITICAL(&lock_);
            incoming_ = {0, 0, req.client, static_cast<uint64_t>(esp_timer_get_time())};
            portEXIT_CRITICAL(&lock_);
            receipt_.message = "Manual driving enabled";
            break;
        case Action::DisableDrive:
            if (!driveClient_ || driveClient_ != req.client) return reject("This browser has no manual driving session");
            disableDrive();
            receipt_.message = "Autonomous self-balancing";
            break;
        case Action::Tune: {
            if (driveClient_ && driveClient_ != req.client) return reject("Only the driving browser can tune in manual mode");
            Settings next = settings_;
            next.pid() = req.settings.pid();
            next.motion.trim = req.settings.motion.trim;
            next.motion.driveAngle = req.settings.motion.driveAngle;
            next.motion.steering = req.settings.motion.steering;
            next.motion.setpointSlew = req.settings.motion.setpointSlew;
            next.motion.returnSlew = req.settings.motion.returnSlew;
            if (!apply(next)) reject("Invalid PID/motion settings or backend rejected them");
            else recovery_.reset();
            break;
        }
        case Action::Configure:
        case Action::Load:
        case Action::Defaults:
            if (mode_.armed() || calibration_.active()) return reject("Disarm and finish calibration first");
            if (!apply(req.settings)) reject("Invalid settings or controller hardware unavailable");
            break;
        case Action::TelemetryRate:
            settings_.telemetryHz = req.settings.telemetryHz;
            ++sample_.revision;
            break;
        case Action::Save:
            if (mode_.armed() || calibration_.active()) return reject("Disarm and finish calibration before saving");
            saving_ = true;
            break;
        case Action::Reset:
        case Action::ResetIntegral:
            if (driveClient_ && driveClient_ != req.client) return reject("Only the driving browser can reset in manual mode");
            if (req.action == Action::Reset) pid_->reset();
            else if (pid_->capabilities() & IntegralReset) pid_->resetIntegral();
            else return reject("Integral reset is unavailable");
            break;
        case Action::Calibrate:
            if (mode_.armed() || simulated() || !measured.valid || calibration_.active()) {
                return reject("Disarm and connect a working IMU before calibrating");
            }
            mode_.disarm();
            calibration_.start(CalibrationMode::Level);
            sample_.calibrationMessage = "";
            mode_.calibrating();
            receipt_.message = "Collecting stationary IMU samples";
            break;
        case Action::Zero:
        case Action::CaptureNeutral:
            if (mode_.armed() || simulated() || !bootCalibrated_ || calibration_.active() || !measured.valid ||
                !std::isfinite(sample_[AccelAngle]) || std::abs(measured.rate) > 3) {
                return reject("Disarm and hold the chassis still before capturing an angle");
            }
            mode_.disarm();
            calibration_.start(req.action == Action::Zero ? CalibrationMode::Zero : CalibrationMode::Neutral);
            mode_.calibrating();
            sample_.calibrationMessage = "";
            receipt_.message = "Hold the chassis still while the angle is measured";
            break;
        case Action::Disturb:
        case Action::RestartWave:
            if (!simulated()) return reject("Select Simulation first");
            if (req.action == Action::Disturb) simulation_.disturb(settings_.simulation.disturbance);
            else {
                disable();
                simulation_.reset();
                receipt_.message = "Simulation restarted";
            }
            break;
    }
}

void Application::checkCalibration(const ImuSample& raw, PIDInput& measured, uint64_t now) {
    if (simulated()) return;
    if (raw.valid) {
        imuSeen_ = true;
        if (!bootCalibrated_ && !calibration_.active()) {
            calibration_.start(CalibrationMode::Gyro);
            mode_.calibrating();
        }
    } else if (!mode_.armed() && mode_.latchedFault() == Fault::None &&
               (imuSeen_ || now - bootAtUs_ >= 2000000)) {
        fault(Fault::Imu);
    }

    if (!calibration_.active()) return;
    const auto calibrationMode = calibration_.mode();
    int result = calibration_.sample(raw, settings_.controlHz * 2, settings_.imu);
    if (result == 0) return;
    if (result > 0 && calibrationMode == CalibrationMode::Neutral) {
        Settings next = settings_;
        next.motion.trim = calibration_.referenceAngle();
        if (!validSettings(next)) result = -1;
        else {
            settings_.motion.trim = next.motion.trim;
            balance_.reset(next.motion.trim);
        }
    }
    if (result > 0) {
        bootCalibrated_ = true;
        fusion_.reset();
        measured.valid = false; // Await an estimate built with the new bias.
        ++sample_.revision;
    }
    if (calibrationMode == CalibrationMode::Level) sample_.calibrationMessage = result > 0 ?
        "IMU calibrated. Save to keep it after reboot." : "Calibration failed. Check the axes and hold the sensor level and still.";
    if (calibrationMode == CalibrationMode::Zero) sample_.calibrationMessage = result > 0 ?
        "Upright zero set. Save to keep it after reboot." : "Upright zero failed. Hold the chassis still and retry.";
    if (calibrationMode == CalibrationMode::Neutral) sample_.calibrationMessage = result > 0 ?
        "Neutral angle captured. Save to keep it after reboot." :
        "Neutral capture failed. Hold the chassis still within the permitted neutral range.";
    if (result > 0 || bootCalibrated_) mode_.waiting();
}

void Application::frame(uint64_t now, float dt, uint64_t dtUs) {
    Request request{};
    portENTER_CRITICAL(&lock_);
    auto drive = incoming_;
    const bool emergency = emergency_, stop = stopRequested_;
    const bool requestPending = hasRequest_, saveDone = saveDone_;
    if (requestPending) request = pending_;
    hasRequest_ = emergency_ = stopRequested_ = saveDone_ = false;
    portEXIT_CRITICAL(&lock_);

    if (stop) {
        if (emergency) fault(Fault::EmergencyStop);
        else disable();
    }
    if (saveDone) saving_ = false;

    sample_.timestampUs = now;
    if (dtUs > periodUs_ + periodUs_ / 2) missed_ += (dtUs + periodUs_ / 2) / periodUs_ - 1;
    hz_ += .05f * (1000000.f / std::max<uint64_t>(dtUs, 1) - hz_);
    sample_[LoopHz] = hz_;
    sample_[Jitter] = static_cast<int64_t>(dtUs) - static_cast<int64_t>(periodUs_);
    sample_[Deadlines] = missed_;

    ImuSample raw;
    Inclination inclination;
    PIDInput in;
    sample_[ImuUs] = NAN;
    if (simulated()) {
        const auto motors = motor_->telemetry();
        in = simulation_.sample(settings_.simulation, dt, (motors.command[0] + motors.command[1]) * .5f, now);
    } else {
        const auto before = esp_timer_get_time();
        if (!imuReady_ && !mode_.armed() && now >= imuRetryAt_) {
            imuRetryAt_ = now + 1000000;
            imuReady_ = imu_.begin(settings_.controlHz);
        }
        if (imuReady_) {
            raw = imu_.read();
            imuReady_ = raw.valid;
            sample_[ImuUs] = esp_timer_get_time() - before;
        }
        inclination = fusion_.update(raw, settings_.imu, dt, mode_.armed());
        in = {0, inclination.angle, inclination.rate, now, inclination.valid};
    }
    sample_[AccelAngle] = inclination.accel;
    checkCalibration(raw, in, now);

    if (now >= auxAt_) {
        auxAt_ = now + 250000;
        motor_->sampleAux();
        battery_ = simulated() ? NAN : readBatteryVolts();
    }
    const bool beforeSimulation = simulated();
    const auto beforeController = settings_.controller;
    const bool timingOk = (watchdogReady_ || simulated()) &&
        dtUs <= periodUs_ * settings_.safety.watchdogPeriods;
    const Fault active = safety_.check(settings_.safety, in, pid_->healthy(), motor_->healthy(),
                                      timingOk, !simulated() && batterySenseAvailable(), battery_,
                                      inclination.sideways);
    if (mode_.armed() && active != Fault::None) fault(active);
    if (!mode_.armed() && !simulated() && mode_.latchedFault() == Fault::None) {
        if (!watchdogReady_) fault(Fault::Timing);
        else if (!motor_->healthy()) fault(Fault::Motor);
        else if (!pid_->healthy()) fault(Fault::PID);
        else if (active == Fault::Battery) fault(active);
    }
    const bool calibrated = (simulated() || bootCalibrated_) && !calibration_.active() && !saving_;
    const char* armIssue = safety_.armPoseIssue(settings_.safety, in, settings_.motion.trim,
                                              simulated(), inclination.accel, inclination.sideways);
    if (saving_) armIssue = "Wait for settings to finish saving.";
    else if (!calibrated) armIssue = "Hold the chassis still while the IMU calibrates.";
    else if (active == Fault::Timing) armIssue = "Wait for the control loop timing to settle.";
    else if (!armIssue && active != Fault::None) armIssue = "Clear the active safety condition before arming.";
    const bool upright = armIssue == nullptr;
    const bool confirmed = mode_.activationReady(now, upright, settings_.safety.armConfirmMs);
    const bool driveSafe = active == Fault::None && safety_.canDrive(settings_.safety, in);
    sample_.canArm = mode_.state() == OperatingState::WaitingUpright && (simulated() ? upright : confirmed);
    sample_.armHint = sample_.canArm ? "" : (armIssue ? armIssue : "Hold this position until arming is ready.");
    sample_.canRearm = mode_.latchedFault() != Fault::None && calibrated && SafetySupervisor::canRearm(active);
    const auto driveNow = static_cast<uint64_t>(esp_timer_get_time());
    if (mode_.driving() && (!driveSafe || drive.client != driveClient_ || !online(driveClient_) ||
                           !drive.fresh(driveNow, settings_.safety.commandTimeoutMs))) {
        disableDrive();
        drive = {};
    }
    sample_.canDrive = mode_.state() == OperatingState::Balancing && driveSafe;
    if (requestPending) {
        if (stop) receipt_ = {request.id, "Stop requested", false};
        else handle(request, in);
    } else if (confirmed && !simulated() && mode_.automaticPending(settings_.safety.autoBalance)) {
        arm();
    }
    if (beforeSimulation != simulated() || beforeController != settings_.controller) {
        in.valid = false;
        raw.valid = false;
        inclination = {};
    }

    if (!mode_.driving() || drive.client != driveClient_) drive = {};
    const bool simulationPreview = simulated() && in.valid;
    if (!mode_.armed() && simulated()) pid_->setEnabled(simulationPreview);
    const auto wheels = encoders_.sample(now, settings_.encoders, settings_.speed.enabled);
    sample_[LeftEncoderCount] = wheels[0].count;
    sample_[RightEncoderCount] = wheels[1].count;
    sample_[LeftEncoderRejected] = wheels[0].rejectedEdges;
    sample_[RightEncoderRejected] = wheels[1].rejectedEdges;
    sample_[LeftWheelSpeed] = wheels[0].speed;
    sample_[RightWheelSpeed] = wheels[1].speed;
    sample_[WheelSpeed] = (wheels[0].speed + wheels[1].speed) * .5f;
    sample_[WheelAcceleration] = (wheels[0].acceleration + wheels[1].acceleration) * .5f;
    sample_[WheelPosition] = (wheels[0].distance + wheels[1].distance) * .5f;

    const bool speedMode = !simulated() && settings_.speed.enabled;
    WheelTarget target;
    if (speedMode && mode_.armed() && driveSafe) {
        target = wheelFeedback_.update(settings_, drive, sample_[WheelSpeed], sample_[WheelPosition], dt);
    } else {
        wheelFeedback_.reset();
    }
    const float requestedLean = speedMode ? target.lean :
        BalanceController::manualLean(settings_.motion, drive.forward);
    const auto pidStart = esp_timer_get_time();
    const bool autonomous = mode_.state() == OperatingState::Balancing &&
                            settings_.controller == ControllerKind::Digital;
    const auto result = balance_.update(*pid_, in, settings_.motion, requestedLean, dt,
                                        autonomous ? settings_.fallBoostPct : 0);
    sample_[PidUs] = esp_timer_get_time() - pidStart;
    const float correctionLimit = std::min(settings_.pid().outputLimit, motor_->commandLimit());
    sample_[CorrectionLimit] = correctionLimit;
    MotorCorrection correction;
    if (mode_.armed()) {
        if (!result.valid || result.fault || !pid_->healthy()) fault(Fault::PID);
        else if (!simulated() && recovery_.timedOut(now, result, correctionLimit)) {
            fault(Fault::Recovery);
        }
        else {
            correction = balance_.drive(*motor_, settings_.motion, drive, result);
            if (!motor_->healthy()) {
                fault(Fault::Motor);
                correction = {};
            }
        }
    }
    if (!mode_.armed()) drive = {};
    sample_.neutral = drive.forward == 0 && drive.turn == 0;
    sample_.canArm &= mode_.state() == OperatingState::WaitingUpright && !calibration_.active() &&
        in.valid && !saving_;
    if (mode_.state() != OperatingState::WaitingUpright) sample_.armHint = "";
    sample_.canRearm &= mode_.latchedFault() != Fault::None;
    sample_.canDrive = mode_.state() == OperatingState::Balancing && driveSafe;
    sample_.valid = in.valid;
    sample_.fault = mode_.latchedFault();
    sample_[NeutralAngle] = settings_.motion.trim;
    sample_[DriveOffset] = balance_.driveOffset();
    sample_[HoldError] = mode_.armed() ? target.positionError : NAN;
    sample_[TargetSpeed] = mode_.armed() ? target.speed : NAN;
    sample_[FilteredSpeed] = mode_.armed() ? target.filteredSpeed : NAN;
    sample_[SpeedLean] = mode_.armed() && std::isfinite(target.speed) ? target.lean : NAN;
    sample_[BalanceCorrection] = correction.balance;
    sample_[SteeringCorrection] = correction.steering;
    collect(raw, inclination, in, result, drive);
    sample_[Battery] = simulated() ? NAN : battery_;
    sample_[LoopUs] = esp_timer_get_time() - now;
    publish();
}

void Application::collect(const ImuSample& raw, const Inclination& tilt, const PIDInput& in,
                          const PIDResult& result, const DriveCommand& drive) {
    for (size_t i = 0; i < 3; ++i) {
        sample_.values[Ax + i] = raw.valid ? raw.accel[i] : NAN;
        sample_.values[Gx + i] = raw.valid ? raw.gyro[i] : NAN;
    }
    sample_[AccelAngle] = tilt.accel;
    sample_[SideTilt] = tilt.sideways;
    sample_[AccelNorm] = tilt.accelNorm;
    sample_[AccelWeight] = tilt.accelWeight;
    sample_[GyroAngle] = tilt.integrated;
    sample_[Angle] = in.valid ? in.angle : NAN;
    sample_[Rate] = in.valid ? in.rate : NAN;
    sample_[Setpoint] = in.setpoint;
    sample_[MeasuredAngle] = sample_[Angle];
    sample_[Error] = in.valid ? in.setpoint - in.angle : NAN;

    const auto p = pid_->telemetry();
    sample_.pidTerms = p.terms;
    sample_[P] = p.p;
    sample_[FallBoost] = p.fallBoost;
    sample_[I] = p.i;
    sample_[D] = p.d;
    sample_[Integral] = p.integral;
    sample_[Derivative] = p.derivative;
    sample_[Raw] = p.raw;
    sample_[Output] = result.output;
    sample_[Saturated] = result.valid ? float(result.saturated) : NAN;
    sample_[Dac0] = p.dac[0];
    sample_[Dac1] = p.dac[1];
    sample_[Adc] = p.adcVolts;
    sample_[AnalogNorm] = p.analogOutput;
    for (size_t i = 0; i < 3; ++i) sample_.values[WiperP + i] = p.wiper[i];
    for (size_t i = 0; i < p.taps.size(); ++i) sample_.values[TapA + i] = p.taps[i];

    const auto m = motor_->telemetry();
    sample_[Left] = m.command[0];
    sample_[Right] = m.command[1];
    sample_[LeftPwm] = simulated() ? NAN : m.pwm[0];
    sample_[RightPwm] = simulated() ? NAN : m.pwm[1];
    sample_[LeftDir] = m.direction[0];
    sample_[RightDir] = m.direction[1];
    sample_[LeftCurrent] = m.current[0];
    sample_[RightCurrent] = m.current[1];
    sample_[Forward] = drive.forward;
    sample_[Steering] = drive.turn;
}
