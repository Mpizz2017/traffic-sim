#pragma once
#include "../road/RoadNetwork.h"
#include "../vehicle/Car.h"
#include "../vehicle/Truck.h"
#include "../core/SimConfig.h"
#include <random>
#include <iostream>

// ------------------------------------------------------------
// TrafficManager
//
// Handles live addition and removal of vehicles at runtime.
// Spawn: picks a random road/lane, finds the largest gap,
//        inserts a car there if it's safe.
// Despawn: removes the rearmost vehicle on the least-loaded
//          lane to avoid pulling cars out of jams.
// ------------------------------------------------------------
class TrafficManager {
public:
    TrafficManager(RoadNetwork& network)
        : network_(network), rng_(42) {}

    // Add `count` vehicles spread across the network
    int spawnVehicles(int count = 1) {
        int spawned = 0;
        for (int i = 0; i < count; ++i)
            if (spawnOne()) ++spawned;
        return spawned;
    }

    // Remove `count` vehicles from the network
    int despawnVehicles(int count = 1) {
        int removed = 0;
        for (int i = 0; i < count; ++i)
            if (despawnOne()) ++removed;
        return removed;
    }

    int totalVehicles() const {
        int n = 0;
        for (const auto& road : network_.roads())
            for (const auto& lane : road->lanes())
                n += static_cast<int>(lane->vehicleCount());
        return n;
    }

    // Target density as vehicles-per-km-per-lane (read-only display)
    float densityVehPerKmPerLane() const {
        float totalLaneKm = 0.f;
        for (const auto& road : network_.roads())
            totalLaneKm += (road->totalLength() / PIXELS_PER_METRE / 1000.f)
                           * road->numLanes();
        return totalLaneKm > 0.f
               ? static_cast<float>(totalVehicles()) / totalLaneKm
               : 0.f;
    }

private:
    RoadNetwork& network_;
    std::mt19937 rng_;
    int          seedCounter_ = 1000;

    bool spawnOne() {
        // Collect all eligible roads (long enough to matter)
        std::vector<Road*> candidates;
        for (auto& road : network_.roads())
            if (road->totalLength() / PIXELS_PER_METRE >= MIN_ROAD_LENGTH)
                candidates.push_back(road.get());

        if (candidates.empty()) return false;

        // Pick a random road, then a random lane
        std::uniform_int_distribution<int> roadDist(0, (int)candidates.size() - 1);
        Road* road = candidates[roadDist(rng_)];

        std::uniform_int_distribution<int> laneDist(0, road->numLanes() - 1);
        int li = laneDist(rng_);
        Lane& lane = road->lane(li);

        // Find the largest gap in this lane to insert into
        const auto& vehicles = lane.vehicles();
        float bestGapStart = -1.f;
        float bestGapSize  = 0.f;
        float roadLen      = road->totalLength();

        if (vehicles.empty()) {
            bestGapStart = roadLen * 0.5f;
            bestGapSize  = roadLen;
        } else {
            // Check gap before first vehicle (front of lane)
            float frontGap = vehicles.front()->position() - vehicles.front()->vehicleLength();
            if (frontGap > bestGapSize) {
                bestGapSize  = frontGap;
                bestGapStart = frontGap * 0.5f;
            }
            // Check gaps between consecutive vehicles
            for (size_t i = 0; i + 1 < vehicles.size(); ++i) {
                float gapStart = vehicles[i+1]->position() + vehicles[i+1]->vehicleLength() / 2.f;
                float gapEnd   = vehicles[i]->position()   - vehicles[i]->vehicleLength()   / 2.f;
                float gap      = gapEnd - gapStart;
                if (gap > bestGapSize) {
                    bestGapSize  = gap;
                    bestGapStart = gapStart + gap * 0.5f;
                }
            }
            // Check gap after last vehicle (rear of lane)
            float rearPos  = vehicles.back()->position();
            float rearGap  = rearPos - vehicles.back()->vehicleLength();
            if (rearGap > bestGapSize) {
                bestGapSize  = rearGap;
                bestGapStart = rearPos * 0.5f;
            }
        }

        // Minimum safe gap: need room to safely fit
        const float minSafeGap = 25.f;  // metres
        if (bestGapSize < minSafeGap) return false;

        float spd = SPAWN_SPEED + (seedCounter_ % 5) - 2.f;
        auto car  = std::make_unique<Car>(bestGapStart, spd,
                                          Personality::random(seedCounter_++));
        car->setLaneIndex(li);
        lane.addVehicle(std::move(car));
        return true;
    }

    bool despawnOne() {
        // Find the lane with the most vehicles and remove its rearmost car
        Lane*  targetLane = nullptr;
        Road*  targetRoad = nullptr;
        size_t maxCount   = 0;

        for (auto& road : network_.roads()) {
            for (int li = 0; li < road->numLanes(); ++li) {
                Lane& lane = road->lane(li);
                if (lane.vehicleCount() > maxCount) {
                    maxCount    = lane.vehicleCount();
                    targetLane  = &lane;
                    targetRoad  = road.get();
                }
            }
        }

        if (!targetLane || maxCount == 0) return false;

        // Remove the rearmost vehicle (lowest position)
        const auto& vehicles = targetLane->vehicles();
        int rearmostId = vehicles.back()->id();  // vehicles sorted front→back, last = rearmost
        targetLane->removeVehicle(rearmostId);
        return true;
    }
};
