#pragma once
#include "RoadNetwork.h"
#include "../vehicle/Car.h"
#include "../core/SimConfig.h"
#include <vector>
#include <iostream>

// ------------------------------------------------------------
// StraightHighway
//
// Builds a long straight multi-lane road in the RoadNetwork.
// Vehicles that exit the end are routed back to the start via
// the junction graph (start and end share the same node ID),
// creating an infinite loop — good for studying phantom jams
// without map edge effects.
// ------------------------------------------------------------
namespace StraightHighway {

static constexpr float  LENGTH_METRES = 80467.f;  // 50 miles in metres
static constexpr int    NUM_LANES     = 3;
static constexpr long long LOOP_NODE  = -1LL;      // synthetic node ID for loopback

inline void build(RoadNetwork& network) {
    // Single straight segment along the X axis
    // Using pixel coords: 1 metre = PIXELS_PER_METRE pixels
    // Points in metres
    std::vector<sf::Vector2f> points;
    const int samples = 100;
    for (int i = 0; i <= samples; ++i)
        points.push_back({ i * LENGTH_METRES / samples, 0.f });

    network.addRoad(std::move(points), NUM_LANES,
                    "Straight Highway", LOOP_NODE, LOOP_NODE);

    // Build the graph — the shared LOOP_NODE means the road's exit
    // points back to its own entry, creating a circular track
    network.buildGraph();

    std::cout << "[StraightHighway] Built " << (LENGTH_METRES / 1609.f)
              << " mile straight, " << NUM_LANES << " lanes\n";
}

inline void spawnVehicles(RoadNetwork& network, const DensityConfig& density) {
    int seed  = 0;
    int count = 0;

    for (auto& road : network.roads()) {
        float len     = road->totalLength() / PIXELS_PER_METRE;
        int   perLane = std::min(
            static_cast<int>(len / MIN_SPAWN_GAP) - 1,
            static_cast<int>(len / (80467.f / density.vehiclesPerLane))
        );
        perLane = std::max(1, perLane);

        for (int li = 0; li < road->numLanes(); ++li) {
            float spacing    = road->totalLength() / (perLane + 1);
            float laneOffset = li * (spacing / road->numLanes());

            for (int i = 0; i < perLane; ++i) {
                float pos = spacing * (i + 1) + laneOffset;
                pos = std::min(pos, road->totalLength() - 20.f);

                float spd = density.spawnSpeed + (seed % 7) - 3.f;
                road->lane(li).addVehicle(
                    std::make_unique<Car>(pos, spd, Personality::random(seed)));
                ++seed;
                ++count;
            }
        }
    }

    std::cout << "[StraightHighway] Density: " << density.label
              << " | Spawned " << count << " vehicles\n";
}

} // namespace StraightHighway
