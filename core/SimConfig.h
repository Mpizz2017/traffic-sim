#pragma once

// ============================================================
// SimConfig.h  —  tweak everything from here
// ============================================================

// --- Vehicle composition ---
// Probability 0.0–1.0 that a spawned vehicle is a truck.
// Set to 0.0 for car-only roads like the Merritt Parkway.
static constexpr float TRUCK_SPAWN_RATE   = 0.0f;   // 0.0 = no trucks

// Vehicles spawned per lane per road segment.
// Lower this if vehicles are too crowded on short segments.
static constexpr int   VEHICLES_PER_LANE  = 15;

// Minimum road segment length (metres) before we bother spawning on it.
// Short OSM connector stubs cause the "stuck at start" bug — skip them.
static constexpr float MIN_ROAD_LENGTH    = 150.0f;

// Minimum gap between spawned vehicles (metres).
// Prevents spawning into each other on short segments.
static constexpr float MIN_SPAWN_GAP      = 18.0f;

// Starting speed for all spawned vehicles (m/s).
static constexpr float SPAWN_SPEED        = 28.0f;   // ~100 km/h

// --- Vehicle graphics scale ---
// Multiplier on top of the physical vehicle length/width.
// 1.0 = true to scale.  Increase if vehicles look too tiny.
static constexpr float VEHICLE_DRAW_SCALE = 1.4f;

// --- Coordinate system ---
// All simulation positions, gaps, and distances are in METRES.
// METERS_TO_PX is used ONLY in the renderer to convert to screen pixels.
static constexpr float PIXELS_PER_METRE   = 3.0f;
static constexpr float METERS_TO_PX       = PIXELS_PER_METRE;

// --- Traffic density presets ---
// Select via CLI: ./traffic-sim merritt light
// Overrides VEHICLES_PER_LANE at startup

enum class DensityPreset { LIGHT, MODERATE, RUSH_HOUR, GRIDLOCK };

struct DensityConfig {
    DensityPreset preset;
    int           vehiclesPerLane;  // overrides VEHICLES_PER_LANE
    float         spawnSpeed;       // m/s — gridlock starts slower
    const char*   label;
};

inline DensityConfig getDensityConfig(const std::string& name) {
    if (name == "light")    return { DensityPreset::LIGHT,     6,  30.f, "Light"    };
    if (name == "rush")     return { DensityPreset::RUSH_HOUR, 20, 25.f, "Rush Hour" };
    if (name == "gridlock") return { DensityPreset::GRIDLOCK,  35, 15.f, "Gridlock"  };
    /* default: moderate */ return { DensityPreset::MODERATE,  12, 28.f, "Moderate"  };
}
static constexpr float SIM_STEP           = 0.05f;   // physics tick (seconds)

// --- Window ---
static constexpr unsigned WINDOW_W        = 1400;
static constexpr unsigned WINDOW_H        = 700;
