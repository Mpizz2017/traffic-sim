#pragma once
#include "Lane.h"
#include "../core/SimConfig.h"
#include <SFML/System/Vector2.hpp>
#include <vector>
#include <memory>
#include <string>
#include <cmath>

class Road {
public:
    struct ExitEvent {
        std::unique_ptr<Vehicle> vehicle;
        int                      laneIndex;
        float                    exitHeading;
    };

    struct StepResult {
        std::vector<ExitEvent> exits;
    };

    bool isRamp = false;

    Road() = default;

    void init(std::vector<sf::Vector2f> points, int numLanes,
              long long startNodeId = 0, long long endNodeId = 0,
              bool ramp = false)
    {
        points_      = std::move(points);
        numLanes_    = numLanes;
        startNodeId_ = startNodeId;
        endNodeId_   = endNodeId;
        isRamp       = ramp;
        totalLength_ = computeLength();

        lanes_.clear();
        for (int i = 0; i < numLanes_; ++i) {
            auto lane = std::make_unique<Lane>();
            lane->setLaneIndex(i);
            lane->setMaxLaneIndex(numLanes_ - 1);
            lanes_.push_back(std::move(lane));
        }
        for (int i = 0; i < numLanes_; ++i) {
            Lane* left  = (i > 0)             ? lanes_[i-1].get() : nullptr;
            Lane* right = (i < numLanes_ - 1) ? lanes_[i+1].get() : nullptr;
            lanes_[i]->setNeighbors(left, right);
        }
    }

    StepResult step(float dt, const std::vector<const Vehicle*>& ghostLeaders = {}) {
        StepResult result;

        std::vector<std::pair<std::unique_ptr<Vehicle>, int>> lcTransfers;
        for (auto& lane : lanes_) {
            const Vehicle* ghost = (lane->laneIndex() < (int)ghostLeaders.size())
                                   ? ghostLeaders[lane->laneIndex()] : nullptr;
            auto requests = lane->step(dt, ghost);
            for (auto& req : requests) {
                int target = lane->laneIndex() + req.direction;
                if (target < 0 || target >= numLanes_) continue;
                auto v = lane->removeVehicle(req.vehicleId);
                if (v) {
                    v->startLaneChangeAnimation(-req.direction * Lane::WIDTH);
                    lcTransfers.push_back({ std::move(v), target });
                }
            }
        }
        for (auto& [v, t] : lcTransfers) {
            v->setLaneIndex(t);
            lanes_[t]->addVehicle(std::move(v));
        }

        static constexpr float EXIT_MARGIN = 8.0f;  // metres
        float exitHeading = headingAt(totalLength_);

        for (auto& lane : lanes_) {
            std::vector<int> ids;
            for (const auto& v : lane->vehicles())
                if (v->position() >= totalLength_ - EXIT_MARGIN)
                    ids.push_back(v->id());
            for (int vid : ids) {
                auto v = lane->removeVehicle(vid);
                if (v) result.exits.push_back({ std::move(v), lane->laneIndex(), exitHeading });
            }
        }
        return result;
    }

    void enterVehicle(std::unique_ptr<Vehicle> v, int laneHint, float entrySpeed) {
        int li = std::clamp(laneHint, 0, numLanes_ - 1);
        // Enter past EXIT_MARGIN so vehicle doesn't immediately re-exit
        float entryPos = std::min(10.0f, totalLength_ * 0.1f);
        v->resetPosition(entryPos, entrySpeed);
        v->setLaneIndex(li);
        lanes_[li]->addVehicle(std::move(v));
    }

    sf::Vector2f worldPosition(float distance, int laneIdx, float lateralAnim = 0.f) const {
        if (points_.size() < 2) return { 0.f, 0.f };
        float rem = std::clamp(distance, 0.f, totalLength_);
        size_t seg = 0;
        for (; seg + 1 < points_.size() - 1; ++seg) {
            sf::Vector2f d = points_[seg+1] - points_[seg];
            float len = std::sqrt(d.x*d.x + d.y*d.y);
            if (rem <= len) break;
            rem -= len;
        }
        sf::Vector2f a = points_[seg];
        sf::Vector2f b = points_[seg + 1 < points_.size() ? seg + 1 : seg];
        sf::Vector2f dir = b - a;
        float len = std::sqrt(dir.x*dir.x + dir.y*dir.y);
        if (len < 0.001f) return a;
        sf::Vector2f unit = dir / len;
        sf::Vector2f perp = { -unit.y, unit.x };
        float t = std::clamp(rem / len, 0.f, 1.f);
        float lateral = lanes_[std::clamp(laneIdx,0,numLanes_-1)]->lateralCentre(numLanes_)
                      + lateralAnim;  // all in metres
        return a + unit * (t * len) + perp * lateral;
    }

    float headingAt(float distance) const {
        float rem = std::clamp(distance, 0.f, totalLength_);
        for (size_t seg = 0; seg + 1 < points_.size(); ++seg) {
            sf::Vector2f d = points_[seg+1] - points_[seg];
            float len = std::sqrt(d.x*d.x + d.y*d.y);
            if (rem <= len || seg + 2 == points_.size())
                return std::atan2(d.y, d.x);
            rem -= len;
        }
        return 0.f;
    }

    float entryHeading() const {
        if (points_.size() < 2) return 0.f;
        sf::Vector2f d = points_[1] - points_[0];
        return std::atan2(d.y, d.x);
    }

    float       totalLength()  const { return totalLength_; }
    int         numLanes()     const { return numLanes_; }
    long long   startNodeId()  const { return startNodeId_; }
    long long   endNodeId()    const { return endNodeId_; }
    Lane&       lane(int i)          { return *lanes_[i]; }
    const Lane& lane(int i)    const { return *lanes_[i]; }
    const std::vector<std::unique_ptr<Lane>>& lanes() const { return lanes_; }
    const std::vector<sf::Vector2f>&          points() const { return points_; }

    std::string name;

private:
    std::vector<sf::Vector2f>          points_;
    std::vector<std::unique_ptr<Lane>> lanes_;
    int       numLanes_    = 1;
    float     totalLength_ = 0.f;
    long long startNodeId_ = 0;
    long long endNodeId_   = 0;

    float computeLength() const {
        float total = 0.f;
        for (size_t i = 0; i + 1 < points_.size(); ++i) {
            sf::Vector2f d = points_[i+1] - points_[i];
            total += std::sqrt(d.x*d.x + d.y*d.y);
        }
        return total;
    }
};
