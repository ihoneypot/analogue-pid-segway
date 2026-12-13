#include "hardware.h"
#include <Arduino.h>
#include <Wire.h>

bool Mpu6050::write(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(board::imuAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool Mpu6050::read(uint8_t reg, uint8_t* bytes, size_t count) {
    Wire.beginTransmission(board::imuAddress);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 ||
        Wire.requestFrom(uint8_t(board::imuAddress), count, true) != count) return false;
    for (size_t i = 0; i < count; ++i) bytes[i] = Wire.read();
    return true;
}

bool Mpu6050::begin(int hz) {
    if (!started_) {
        started_ = Wire.begin(board::sda, board::scl, 400000);
        Wire.setTimeOut(2);
    }
    uint8_t id = 0;
    return started_ && read(0x75, &id, 1) && id == 0x68 &&
        write(0x6B, 0x01) &&       // Wake, PLL referenced to X gyroscope.
        write(0x1A, 0x03) &&       // 42/44 Hz DLPF, 1 kHz gyro base rate.
        write(0x1B, 0x08) &&       // +/-500 deg/s.
        write(0x1C, 0x08) &&       // +/-4 g.
        setRate(hz);
}

bool Mpu6050::setRate(int hz) {
    return write(0x19, uint8_t(1000 / hz - 1));
}

ImuSample Mpu6050::read() {
    ImuSample sample;
    uint8_t bytes[14]{};
    if (!started_ || !read(0x3B, bytes, sizeof bytes)) return sample;
    const auto signedWord = [&](size_t i) { return int16_t(uint16_t(bytes[i]) << 8 | bytes[i + 1]); };
    bool allZero = true, allOnes = true;
    for (auto byte : bytes) {
        allZero &= byte == 0;
        allOnes &= byte == 0xff;
    }
    if (allZero || allOnes) return sample;
    for (size_t axis = 0; axis < 3; ++axis) {
        sample.accel[axis] = signedWord(2 * axis) / 8192.f;
        sample.gyro[axis] = signedWord(8 + 2 * axis) / 65.5f;
    }
    sample.valid = true;
    return sample;
}

static float adcVolts(int pin) {
    const float volts = analogReadMilliVolts(pin) * .001f;
    return volts < board::maxAdcVolts ? volts : NAN;
}

bool L298PMotorDriver::begin() {
    const board::MotorPins pins[]{board::left, board::right};
    for (auto p : pins) {
        for (int pin : {p.pwm, p.direction, p.brake}) {
            pinMode(pin, OUTPUT);
            digitalWrite(pin, LOW);
        }
        if (p.currentAdc >= 0) analogSetPinAttenuation(p.currentAdc, ADC_11db);
    }
    return configure(config_, defaultMotorRampMs);
}

bool L298PMotorDriver::configure(const MotorConfig& config, int) {
    if (enabled_) return false;
    stop();
    const int pins[]{board::left.pwm, board::right.pwm};
    bool ok = true;
    for (size_t i = 0; i < 2; ++i) {
        if (!attached_[i]) attached_[i] = ledcAttach(pins[i], config.frequency, 10);
        else if (!ready_ || config.frequency != config_.frequency) {
            ok &= ledcChangeFrequency(pins[i], config.frequency, 10) != 0;
        }
        ok &= attached_[i];
        if (attached_[i]) ok &= ledcWrite(pins[i], 0);
    }
    if (ok) config_ = config;
    return ready_ = ok;
}

void L298PMotorDriver::apply(size_t index, const board::MotorPins& pins,
                            const MotorChannelConfig& config, float command) {
    const float normalized = limit(command);
    sample_.command[index] = normalized;
    const float magnitude = std::abs(normalized);
    const float duty = magnitude > .001f ?
        std::clamp(magnitude * config.compensation, config.minimum, config.maximum) : 0;
    const bool reverse = (command < 0) != config.invert;
    const float direction = reverse ? -1 : 1;
    if (duty > 0 && sample_.direction[index] != direction) {
        ready_ &= ledcWrite(pins.pwm, 0);
        digitalWrite(pins.direction, reverse ? LOW : HIGH);
        sample_.direction[index] = direction;
    }
    digitalWrite(pins.brake, LOW);
    ready_ &= ledcWrite(pins.pwm, std::lround(duty * 1023));
    sample_.pwm[index] = duty;
}

void L298PMotorDriver::setOutputs(float left, float right) {
    if (!enabled_ || !ready_ || !std::isfinite(left) || !std::isfinite(right)) {
        stop();
        return;
    }
    apply(0, board::left, config_.left, left);
    if (ready_) apply(1, board::right, config_.right, right);
    if (!ready_) stop();
}

void L298PMotorDriver::setEnabled(bool enable) {
    stop();
    enabled_ = enable && ready_;
}

void L298PMotorDriver::stop() {
    const board::MotorPins pins[]{board::left, board::right};
    for (size_t i = 0; i < 2; ++i) {
        if (attached_[i]) ready_ &= ledcWrite(pins[i].pwm, 0);
        else digitalWrite(pins[i].pwm, LOW);
        digitalWrite(pins[i].brake, LOW);
        sample_.command[i] = sample_.pwm[i] = 0;
    }
}

void L298PMotorDriver::brake() {
    stop();
    if (!enabled_ || !ready_) return;
    const board::MotorPins pins[]{board::left, board::right};
    for (size_t i = 0; i < 2; ++i) {
        digitalWrite(pins[i].brake, HIGH);
        ready_ &= ledcWrite(pins[i].pwm, 1023);
        sample_.pwm[i] = 1;
    }
    if (!ready_) stop();
}

void L298PMotorDriver::sampleAux() {
    const board::MotorPins pins[]{board::left, board::right};
    for (size_t i = 0; i < 2; ++i) {
        const auto p = pins[i];
        if (p.currentAdc < 0 || p.ampsPerVolt <= 0) continue;
        const float v = adcVolts(p.currentAdc);
        sample_.current[i] = std::isfinite(v) ? std::max(0.f, (v - p.currentZeroV) * p.ampsPerVolt) : NAN;
    }
}

uint32_t L298PMotorDriver::capabilities() const {
    return Brake | PwmConfig |
        ((board::left.currentAdc >= 0 || board::right.currentAdc >= 0) ? uint32_t(CurrentSense) : 0);
}

void SimulatedMotorDriver::setOutputs(float left, float right) {
    if (!enabled_) return;
    sample_.command[0] = limit(left);
    sample_.command[1] = limit(right);
}

bool batterySenseAvailable() {
    return board::batteryAdc >= 0 && board::batteryVoltsPerVolt > 0;
}

float readBatteryVolts() {
    if (!batterySenseAvailable()) return NAN;
    analogSetPinAttenuation(board::batteryAdc, ADC_11db);
    return adcVolts(board::batteryAdc) * board::batteryVoltsPerVolt;
}
