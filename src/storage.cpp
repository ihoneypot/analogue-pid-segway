#include "storage.h"
#include <Preferences.h>
#include <cstddef>

namespace {
struct Record {
    uint32_t schema = 9;
    Settings settings;
};
struct MotionV1 { float trim, driveAngle, steering, setpointSlew; int balanceSign; };
struct SafetyV1 { float armAngle, fallAngle; int commandTimeoutMs, watchdogPeriods; float lowBatteryV; };
struct SafetyV2 {
    float armAngle, fallAngle;
    int commandTimeoutMs, watchdogPeriods;
    float lowBatteryV;
    bool autoBalance;
};
template<class Motion, class Safety>
struct LegacyRecord {
    uint32_t schema;
    ControllerKind controller;
    int controlHz, telemetryHz;
    PIDConfig digital, analog, simulated;
    ImuConfig imu;
    MotorConfig motor;
    Motion motion;
    Safety safety;
    SimulationConfig simulation;
};
using PreviousRecord = LegacyRecord<MotionConfig, SafetyConfig>;
static_assert(sizeof(PreviousRecord) == offsetof(Record, settings) + offsetof(Settings, encoders));
constexpr char storeName[] = "segway";
constexpr char settingsKey[] = "settings";

template<class Record>
bool readRecord(Preferences& nvs, Record& record) {
    return nvs.getBytes(settingsKey, &record, sizeof record) == sizeof record;
}

template<class Motion, class Safety>
Settings migrate(const LegacyRecord<Motion, Safety>& old, float returnSlew) {
    Settings settings;
    settings.controller = old.controller;
    settings.controlHz = old.controlHz;
    settings.telemetryHz = old.telemetryHz;
    settings.digital = old.digital;
    settings.analog = old.analog;
    settings.simulated = old.simulated;
    settings.imu = old.imu;
    settings.motion = {old.motion.trim, old.motion.driveAngle, old.motion.steering,
                       old.motion.setpointSlew, old.motion.balanceSign, returnSlew};
    const float armAngle = old.safety.armAngle == 6.f ? settings.safety.armAngle : old.safety.armAngle;
    const float recoveryAngle = std::min(old.safety.fallAngle,
                                         std::max(armAngle, settings.safety.recoveryAngle));
    settings.safety = {armAngle, old.safety.fallAngle, old.safety.commandTimeoutMs,
                       old.safety.watchdogPeriods, old.safety.lowBatteryV, settings.safety.autoBalance,
                       settings.safety.armConfirmMs, recoveryAngle};
    settings.simulation = old.simulation;
    return settings;
}
}
bool SettingsStore::load(Settings& out) const {
    Preferences nvs;
    if (!nvs.begin(storeName, true)) return false;
    const auto length = nvs.getBytesLength(settingsKey);
    Settings settings;
    // Load the matching prefix and keep defaults for newly appended controls.
    constexpr auto schema6 = offsetof(Record, settings) + offsetof(Settings, speed);
    constexpr auto schema7 = offsetof(Record, settings) + offsetof(Settings, hold);
    constexpr auto schema8 = offsetof(Record, settings) + offsetof(Settings, motorRampMs);
    if (length == schema6 || length == schema7 || length == schema8) {
        Record record{};
        const uint32_t expected = length == schema6 ? 6u : length == schema7 ? 7u : 8u;
        if (nvs.getBytes(settingsKey, &record, length) != length ||
            record.schema != expected) return false;
        settings = record.settings;
    } else if (length == sizeof(Record)) {
        Record record;
        if (!readRecord(nvs, record) || record.schema != Record{}.schema) return false;
        settings = record.settings;
    } else if (length == sizeof(PreviousRecord)) {
        PreviousRecord old{};
        if (!readRecord(nvs, old) || old.schema < 3 || old.schema > 5) return false;
        settings = migrate(old, old.motion.returnSlew);
        settings.safety = old.safety;
        settings.safety.autoBalance = false;
        if (old.schema >= 4) settings.motor = old.motor;
        settings.motor.left.minimum = 0;
        settings.motor.right.minimum = 0;
    } else if (length == sizeof(LegacyRecord<MotionConfig, SafetyV2>)) {
        LegacyRecord<MotionConfig, SafetyV2> old{};
        if (!readRecord(nvs, old) || old.schema != 2) return false;
        settings = migrate(old, old.motion.returnSlew);
    } else if (length == sizeof(LegacyRecord<MotionV1, SafetyV1>)) {
        LegacyRecord<MotionV1, SafetyV1> old{};
        if (!readRecord(nvs, old) || old.schema != 1) return false;
        settings = migrate(old, old.motion.setpointSlew);
    } else return false;
    if (!validSettings(settings)) return false;
    out = settings;
    return true;
}

bool SettingsStore::save(const Settings& settings) const {
    Preferences nvs;
    if (!validSettings(settings) || !nvs.begin(storeName, false)) return false;
    const Record record{Record{}.schema, settings};
    return nvs.putBytes(settingsKey, &record, sizeof record) == sizeof record;
}
