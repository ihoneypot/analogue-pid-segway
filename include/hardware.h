#pragma once
#include "board.h"
#include "interfaces.h"

struct ImuSample {
    float accel[3]{}, gyro[3]{};
    bool valid = false;
};

class Mpu6050 {
public:
    bool begin(int hz);
    bool setRate(int hz);
    ImuSample read();
private:
    bool write(uint8_t reg, uint8_t value);
    bool read(uint8_t reg, uint8_t* data, size_t bytes);
    bool started_ = false;
};

struct Inclination {
    float accel = NAN, integrated = NAN, angle = NAN, rate = NAN;
    bool valid = false, gravityValid = false;
    float sideways = NAN, accelNorm = NAN, accelWeight = NAN;
};

class SensorFusion {
public:
    Inclination update(const ImuSample&, const ImuConfig&, float dt, bool armed);
    void reset() { *this = {}; }
    static float gravityAngle(const ImuSample&, const ImuConfig&);
private:
    float angle_ = 0, integrated_ = 0;
    bool initialized_ = false;
};

enum class CalibrationMode { Level, Gyro, Zero, Neutral };

class ImuCalibration {
public:
    void start(CalibrationMode mode);
    // Returns 0 while collecting, 1 for a valid measurement, -1 if it moved.
    int sample(const ImuSample&, int samples, ImuConfig&);
    bool active() const { return active_; }
    CalibrationMode mode() const { return mode_; }
    float referenceAngle() const { return referenceAngle_; }
    void cancel() { active_ = false; }
private:
    double accel_[3]{}, gyro_[3]{}, gyroSquared_[3]{}, accelSquared_[3]{};
    int count_ = 0;
    bool active_ = false;
    CalibrationMode mode_ = CalibrationMode::Level;
    float referenceAngle_ = NAN;
};

class L298PMotorDriver final : public IMotorDriver {
public:
    bool begin() override;
    bool configure(const MotorConfig&, int) override;
    void setOutputs(float left, float right) override;
    void setEnabled(bool enable) override;
    void stop() override;
    void brake() override;
    void sampleAux() override;
    MotorTelemetry telemetry() const override { return sample_; }
    uint32_t capabilities() const override;
    bool healthy() const override { return ready_; }
    const char* name() const override { return "L298P"; }
    float commandLimit() const override { return motorCommandLimit(config_); }
private:
    void apply(size_t channel, const board::MotorPins&, const MotorChannelConfig&, float);
    MotorConfig config_{};
    MotorTelemetry sample_{};
    bool attached_[2]{}, enabled_ = false, ready_ = false;
};

// Phase 3 registration point. Implement IMotorDriver for the selected power stage.
class MosfetHBridgeMotorDriver : public IMotorDriver {};

class SimulatedMotorDriver final : public IMotorDriver {
public:
    bool begin() override { setEnabled(false); return true; }
    bool configure(const MotorConfig&, int) override { return true; }
    void setOutputs(float left, float right) override;
    void setEnabled(bool enable) override { enabled_ = enable; stop(); }
    void stop() override { sample_ = {}; }
    void brake() override { stop(); }
    MotorTelemetry telemetry() const override { return sample_; }
    uint32_t capabilities() const override { return 0; }
    bool healthy() const override { return true; }
    const char* name() const override { return "Simulated motor"; }
private:
    bool enabled_ = false;
    MotorTelemetry sample_{};
};

float readBatteryVolts();
bool batterySenseAvailable();
