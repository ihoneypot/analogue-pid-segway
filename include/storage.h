#pragma once
#include "settings.h"

class SettingsStore {
public:
    bool load(Settings&) const;
    bool save(const Settings&) const;
};
