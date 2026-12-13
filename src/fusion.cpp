#include "hardware.h"

static float wrap(float degrees) { return std::remainder(degrees, 360.f); }

float SensorFusion::gravityAngle(const ImuSample& sample, const ImuConfig& c) {
    if (!sample.valid) return NAN;
    const float tilt = c.tiltSign * (sample.accel[c.tiltAxis] - c.accelBias[c.tiltAxis]);
    const float up = c.upSign * (sample.accel[c.upAxis] - c.accelBias[c.upAxis]);
    return std::hypot(tilt, up) >= .25f ?
        std::atan2(tilt, up) * 57.295779513f : NAN;
}

Inclination SensorFusion::update(const ImuSample& sample, const ImuConfig& c, float dt, bool armed) {
    Inclination out;
    if (!sample.valid) {
        reset();
        return out;
    }
    out.accel = wrap(gravityAngle(sample, c) - c.zeroAngle);
    out.rate = c.gyroSign * (sample.gyro[c.gyroAxis] - c.gyroBias[c.gyroAxis]);
    float magnitudeSquared = 0;
    for (size_t i = 0; i < 3; ++i) {
        const float v = sample.accel[i] - c.accelBias[i];
        magnitudeSquared += v * v;
    }
    out.accelNorm = std::sqrt(magnitudeSquared);
    out.accelWeight = 0;
    const bool gravityMagnitudeValid = magnitudeSquared > .65f * .65f && magnitudeSquared < 1.35f * 1.35f;
    out.gravityValid = gravityMagnitudeValid && std::isfinite(out.accel);
    if (gravityMagnitudeValid) {
        // The gyro axis is perpendicular to the plane measured by the pitch accelerometer pair.
        const float lateral = sample.accel[c.gyroAxis] - c.accelBias[c.gyroAxis];
        const float inPitchPlane = std::hypot(sample.accel[c.tiltAxis] - c.accelBias[c.tiltAxis],
                                             sample.accel[c.upAxis] - c.accelBias[c.upAxis]);
        out.sideways = std::atan2(lateral, inPitchPlane) * 57.295779513f;
    }
    if (!initialized_) {
        if (!out.gravityValid) return out;
        angle_ = integrated_ = out.accel;
        out.accelWeight = 1;
        initialized_ = true;
    } else {
        integrated_ = wrap(integrated_ + out.rate * dt);
        angle_ = wrap(angle_ + out.rate * dt);
        if (out.gravityValid) {
            const float residual = wrap(out.accel - angle_);
            float gain = dt / (c.filterSeconds + dt);
            out.accelWeight = 1;
            if (armed) {
                // Wheel acceleration can mimic pitch even when the norm is near 1 g.
                // Reduce the correction on disagreement, fast rotation or excess force.
                const float disagreement = residual / 3.f;
                const float rotation = out.rate / 25.f;
                const float force = (out.accelNorm - 1.f) / .12f;
                out.accelWeight = 1.f / (1.f + disagreement * disagreement +
                                         rotation * rotation + force * force);
                // Bound drift correction even at the shortest configured time constant.
                if (std::abs(residual) > 0) {
                    out.accelWeight = std::min(out.accelWeight, 4.f * dt / (gain * std::abs(residual)));
                }
            }
            angle_ = wrap(angle_ + gain * out.accelWeight * residual);
        }
    }
    out.angle = angle_;
    out.integrated = integrated_;
    out.valid = std::isfinite(out.angle) && std::abs(out.rate) < 495;
    return out;
}

void ImuCalibration::start(CalibrationMode mode) {
    *this = {};
    mode_ = mode;
    active_ = true;
}

int ImuCalibration::sample(const ImuSample& sample, int samples, ImuConfig& c) {
    if (!sample.valid) {
        cancel();
        return -1;
    }
    for (size_t i = 0; i < 3; ++i) {
        accel_[i] += sample.accel[i];
        gyro_[i] += sample.gyro[i];
        accelSquared_[i] += sample.accel[i] * sample.accel[i];
        gyroSquared_[i] += sample.gyro[i] * sample.gyro[i];
    }
    if (++count_ < samples) return 0;
    cancel();
    float accelBias[3], gyroBias[3];
    double gravitySquared = 0;
    const bool level = mode_ == CalibrationMode::Level;
    ImuSample averaged;
    averaged.valid = true;
    for (size_t i = 0; i < 3; ++i) {
        const double a = accel_[i] / count_, g = gyro_[i] / count_;
        const float expected = static_cast<int>(i) == c.upAxis ? c.upSign : 0;
        if (accelSquared_[i] / count_ - a * a > .0025 ||
            gyroSquared_[i] / count_ - g * g > 1.5 ||
            std::abs(g - (level ? 0 : c.gyroBias[i])) > (level ? 20 : 5) ||
            (!level && std::abs(g) > 40) ||
            (level && std::abs(a - expected) > .25)) return -1;
        const double gravity = a - c.accelBias[i];
        gravitySquared += gravity * gravity;
        averaged.accel[i] = a;
        accelBias[i] = a - expected;
        gyroBias[i] = g;
    }
    if (!level && (gravitySquared < .8 * .8 || gravitySquared > 1.2 * 1.2)) return -1;
    if (mode_ == CalibrationMode::Zero || mode_ == CalibrationMode::Neutral) {
        const float zero = SensorFusion::gravityAngle(averaged, c);
        if (!std::isfinite(zero)) return -1;
        if (mode_ == CalibrationMode::Zero) c.zeroAngle = zero;
        else referenceAngle_ = wrap(zero - c.zeroAngle);
    } else {
        if (level) std::copy_n(accelBias, 3, c.accelBias);
        std::copy_n(gyroBias, 3, c.gyroBias);
    }
    return 1;
}
