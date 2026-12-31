#pragma once
#include "sensor_data.h"
#include "finite-state-machines/fsm.h"

// Native stand-in for src/systems.h: only what ekf.cpp reads
struct BaroStore {
    Barometer value;
    void update(Barometer b) { value = b; }
    Barometer getRecent() { return value; }
};
struct RocketData { BaroStore barometer; };
struct RocketSystems { RocketData rocket_data; };