#pragma once
#include "Road.h"
#include "Lane.h"
#include <vector>
#include <memory>
#include <unordered_map>
#include <algorithm>
#include <cmath>
#include <iostream>

class RoadNetwork {
public:
    Road& addRoad(std::vector<sf::Vector2f> points, int numLanes,
                  const std::string& name = "",
                  long long startNode = 0, long long endNode = 0,
                  bool isRamp = false)
    {
        auto road = std::make_unique<Road>();
        road->init(std::move(points), numLanes, startNode, endNode, isRamp);
        road->name = name;
        roads_.push_back(std::move(road));
        return *roads_.back();
    }

    void buildGraph() {
        nodeToRoads_.clear();
        for (auto& road : roads_)
            if (road->startNodeId() != 0)
                nodeToRoads_[road->startNodeId()].push_back(road.get());

        int connected = 0;
        for (auto& road : roads_) {
            long long en = road->endNodeId();
            if (en != 0 && nodeToRoads_.count(en)) ++connected;
        }
        std::cout << "[RoadNetwork] " << roads_.size()
                  << " segments, " << connected << " connected exits\n";
    }

    void step(float dt) {
        std::vector<std::pair<Road::ExitEvent, Road*>> pending;

        for (auto& road : roads_) {
            // Build ghost leaders with virtual positions past the end of this segment
            std::vector<std::unique_ptr<GhostVehicle>> ghostOwners;
            std::vector<const Vehicle*> ghosts(road->numLanes(), nullptr);

            Road* next = findNextRoad(road.get(), road->headingAt(road->totalLength()));
            if (next) {
                for (int li = 0; li < road->numLanes(); ++li) {
                    int nextLi = std::clamp(li, 0, next->numLanes() - 1);
                    const Vehicle* real = next->lane(nextLi).lastVehicle();
                    if (real) {
                        // Place ghost at segmentLength + real.position so gapTo() works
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
            Road* next = findNextRoad(src, evt.exitHeading);
            if (next) {
                float spd = evt.vehicle->speed();
                next->enterVehicle(std::move(evt.vehicle), evt.laneIndex,
                                   spd, evt.entryPos);
            }
        }
    }

    const std::vector<std::unique_ptr<Road>>& roads() const { return roads_; }
    size_t roadCount() const { return roads_.size(); }
    bool   empty()     const { return roads_.empty(); }

private:
    std::vector<std::unique_ptr<Road>>                roads_;
    std::unordered_map<long long, std::vector<Road*>> nodeToRoads_;

    Road* findNextRoad(Road* from, float exitHeading) const {
        long long endNode = from->endNodeId();
        if (endNode == 0) return nullptr;
        auto it = nodeToRoads_.find(endNode);
        if (it == nodeToRoads_.end()) return nullptr;

        const auto& candidates = it->second;
        float ex = std::cos(exitHeading);
        float ey = std::sin(exitHeading);

        Road* best      = nullptr;
        float bestScore = 0.3f;
        for (Road* candidate : candidates) {
            if (candidate == from) continue;
            float entryH = candidate->entryHeading();
            float dot    = ex * std::cos(entryH) + ey * std::sin(entryH);
            if (dot > bestScore) { bestScore = dot; best = candidate; }
        }
        return best;
    }
};
