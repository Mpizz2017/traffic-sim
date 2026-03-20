#pragma once
#include "Road.h"
#include "Lane.h"
#include <vector>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>

class RoadNetwork {
public:
    Road& addRoad(std::vector<sf::Vector2f> points, int numLanes,
                  const std::string& name = "",
                  long long startNode = 0, long long endNode = 0,
                  bool isRamp = false, bool oneway = true,
                  std::vector<long long> allRefs = {})
    {
        auto road = std::make_unique<Road>();
        road->init(std::move(points), numLanes, startNode, endNode, isRamp, std::move(allRefs));
        road->name   = name;
        road->oneway = oneway;
        roads_.push_back(std::move(road));
        return *roads_.back();
    }

    void buildGraph() {
        nodeToRoads_.clear();
        exitRamps_.clear();
        onRamps_.clear();

        // Step 1: build node routing map for ALL roads
        for (auto& road : roads_)
            if (road->startNodeId())
                nodeToRoads_[road->startNodeId()].push_back(road.get());

        // Step 2: collect ALL highway node IDs (including interior nodes)
        // This is critical — ramps often connect to interior nodes of highway ways
        std::unordered_set<long long> hwNodes;
        for (auto& road : roads_) {
            if (!road->isRamp) {
                for (long long nid : road->allNodeRefs())
                    hwNodes.insert(nid);
            }
        }

        // Step 3: classify ramps using oneway direction + highway node adjacency
        // For oneway ramps: start-on-highway = exiting = OFFRAMP
        //                   end-on-highway   = entering = ONRAMP
        // Interior segments (neither end on highway) handled by propagation
        for (auto& road : roads_) {
            if (!road->isRamp) continue;
            bool sHW = hwNodes.count(road->startNodeId()) > 0;
            bool eHW = hwNodes.count(road->endNodeId())   > 0;

            if (sHW && eHW) {
                road->isRamp   = false;
                road->rampType = Road::RampType::NONE;
            } else if (sHW && !eHW) {
                // Starts on highway → leaving → OFFRAMP
                road->rampType = Road::RampType::OFFRAMP;
                exitRamps_[road->startNodeId()].push_back(road.get());
            } else if (eHW && !sHW) {
                // Ends on highway → entering → ONRAMP
                road->rampType = Road::RampType::ONRAMP;
                onRamps_.push_back(road.get());
            }
        }

        // Step 4: propagate through interior ramp chains
        bool changed = true;
        int passes = 0;
        while (changed && passes < 30) {
            changed = false;
            ++passes;
            for (auto& road : roads_) {
                if (!road->isRamp) continue;
                if (road->rampType != Road::RampType::NONE) continue;

                // Forward: if ALL next roads are ONRAMP → this is ONRAMP
                auto nit = nodeToRoads_.find(road->endNodeId());
                if (nit != nodeToRoads_.end()) {
                    int onCount = 0, total = 0;
                    for (Road* nxt : nit->second) {
                        if (nxt == road.get() || !nxt->isRamp) continue;
                        ++total;
                        if (nxt->rampType == Road::RampType::ONRAMP) ++onCount;
                    }
                    if (total > 0 && onCount == total) {
                        road->rampType = Road::RampType::ONRAMP;
                        onRamps_.push_back(road.get());
                        changed = true;
                        continue;
                    }
                }

                // Backward: find roads that end at our start node
                // Only classify if there's exactly one predecessor and it's OFFRAMP
                int predOff = 0, predTotal = 0;
                for (auto& r2 : roads_) {
                    if (r2.get() == road.get() || !r2->isRamp) continue;
                    if (r2->endNodeId() != road->startNodeId()) continue;
                    ++predTotal;
                    if (r2->rampType == Road::RampType::OFFRAMP) ++predOff;
                }
                if (predTotal > 0 && predOff == predTotal) {
                    road->rampType = Road::RampType::OFFRAMP;
                    exitRamps_[road->startNodeId()].push_back(road.get());
                    changed = true;
                }
            }
        }

        // Step 5: report
        int hwCount = 0, onCount = 0, offCount = 0, unkCount = 0;
        for (auto& r : roads_) {
            if (!r->isRamp) { ++hwCount; continue; }
            if (r->rampType == Road::RampType::ONRAMP)  ++onCount;
            else if (r->rampType == Road::RampType::OFFRAMP) ++offCount;
            else ++unkCount;
        }
        std::cout << "[RoadNetwork] " << hwCount << " highway, "
                  << onCount << " on-ramps, " << offCount << " off-ramps, "
                  << unkCount << " unclassified, "
                  << exitRamps_.size() << " exit nodes\n";

        int connected = 0;
        for (auto& road : roads_) {
            long long en = road->endNodeId();
            if (en && nodeToRoads_.count(en)) ++connected;
        }
        std::cout << "[RoadNetwork] " << connected << " connected exits\n";
    }

    void step(float dt) {
        std::vector<std::pair<Road::ExitEvent, Road*>> pending;

        for (auto& road : roads_) {
            // Ghost leaders from next segment
            std::vector<std::unique_ptr<GhostVehicle>> ghostOwners;
            std::vector<const Vehicle*> ghosts(road->numLanes(), nullptr);

            Road* next = findNextRoadForRoad(road.get());
            if (next) {
                for (int li = 0; li < road->numLanes(); ++li) {
                    int nextLi = std::clamp(li, 0, next->numLanes() - 1);
                    const Vehicle* real = next->lane(nextLi).lastVehicle();
                    if (real) {
                        auto ghost = std::make_unique<GhostVehicle>(*real, road->totalLength());
                        ghosts[li] = ghost.get();
                        ghostOwners.push_back(std::move(ghost));
                    }
                }
            }

            auto res = road->step(dt, ghosts);
            for (auto& e : res.exits)
                pending.push_back({ std::move(e), road.get() });
        }

        for (auto& [evt, src] : pending) {
            routeVehicle(std::move(evt), src);
        }
    }

    // --- Exit assignment ---
    // Returns the highway start node of a random off-ramp, or 0
    long long assignRandomExit(float probability = 0.15f) {
        if (exitRamps_.empty()) return 0;
        std::uniform_real_distribution<float> dist(0.f, 1.f);
        if (dist(rng_) > probability) return 0;

        // Pick a random exit node (highway node where ramp starts)
        std::vector<long long> keys;
        for (auto& kv : exitRamps_) keys.push_back(kv.first);
        std::uniform_int_distribution<size_t> pick(0, keys.size() - 1);
        return keys[pick(rng_)];  // this IS the highway end node to watch for
    }

    // Returns all off-ramp roads (for spawning on-ramp vehicles)
    const std::vector<Road*>& onRamps()  const { return onRamps_; }

    // Returns exit ramp for a given highway end node
    Road* exitRampAt(long long nodeId) const {
        auto it = exitRamps_.find(nodeId);
        if (it == exitRamps_.end() || it->second.empty()) return nullptr;
        return it->second[0];
    }

    // Check if a highway node has an exit ramp
    bool hasExitAt(long long nodeId) const {
        return exitRamps_.count(nodeId) > 0;
    }

    const std::vector<std::unique_ptr<Road>>& roads() const { return roads_; }
    size_t roadCount() const { return roads_.size(); }
    bool   empty()     const { return roads_.empty(); }

private:
    std::vector<std::unique_ptr<Road>>                roads_;
    std::unordered_map<long long, std::vector<Road*>> nodeToRoads_;
    std::unordered_map<long long, std::vector<Road*>> exitRamps_;   // exitNode -> offramps
    std::vector<Road*>                                onRamps_;
    std::mt19937 rng_{ std::random_device{}() };

    Road* findNextRoadForRoad(Road* from) const {
        return findNextRoad(from, from->headingAt(from->totalLength()));
    }

    void routeVehicle(Road::ExitEvent evt, Road* src) {
        // Check if this road's end node is the vehicle's assigned exit point
        if (evt.vehicle && evt.vehicle->hasExit()) {
            long long srcEnd = src->endNodeId();
            if (srcEnd == evt.vehicle->exitNodeId()) {
                // Take the off-ramp at this node
                auto it = exitRamps_.find(srcEnd);
                if (it != exitRamps_.end() && !it->second.empty()) {
                    Road* ramp = it->second[0];
                    float spd  = evt.vehicle->speed() * 0.7f;
                    evt.vehicle->clearExit();
                    ramp->enterVehicle(std::move(evt.vehicle),
                                       ramp->numLanes() - 1, spd, evt.entryPos);
                    return;
                }
            }
        }

        // Normal routing — continue on highway or ramp chain
        Road* next = findNextRoad(src, evt.exitHeading);
        if (next) {
            float spd = evt.vehicle->speed();
            next->enterVehicle(std::move(evt.vehicle), evt.laneIndex, spd, evt.entryPos);
        }
        // else: vehicle exits map (map edge or dead end)
    }

    Road* findNextRoad(Road* from, float exitHeading) const {
        long long endNode = from->endNodeId();
        if (!endNode) return nullptr;
        auto it = nodeToRoads_.find(endNode);
        if (it == nodeToRoads_.end()) return nullptr;

        float ex = std::cos(exitHeading);
        float ey = std::sin(exitHeading);

        Road* best      = nullptr;
        float bestScore = 0.3f;
        Road* fallback  = nullptr;  // any road going roughly right way
        float fallScore = -1.f;

        for (Road* candidate : it->second) {
            if (candidate == from) continue;
            // Skip off-ramps in normal routing (vehicles take them via routeVehicle)
            if (candidate->rampType == Road::RampType::OFFRAMP) continue;
            float entryH = candidate->entryHeading();
            float dot    = ex * std::cos(entryH) + ey * std::sin(entryH);
            if (dot > bestScore) { bestScore = dot; best = candidate; }
            if (dot > fallScore) { fallScore = dot; fallback = candidate; }
        }
        // Use fallback if no road met the threshold — prevents vehicles disappearing
        return best ? best : (fallScore > 0.f ? fallback : nullptr);
    }
};
