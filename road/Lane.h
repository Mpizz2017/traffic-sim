#pragma once
#include "../vehicle/Vehicle.h"
#include <vector>
#include <memory>
#include <algorithm>

// ------------------------------------------------------------
// Lane
// Owns a sorted list of vehicles (front-to-back).
// ------------------------------------------------------------
class Lane {
public:
    static constexpr float WIDTH = 3.7f;  // metres

    void setLaneIndex(int i)                    { laneIndex_ = i; }
    void setNeighbors(Lane* left, Lane* right)  { left_ = left; right_ = right; }
    void setMaxLaneIndex(int n)                 { maxLaneIndex_ = n; }

    int   laneIndex()        const { return laneIndex_; }
    Lane* leftNeighbor()     const { return left_;  }
    Lane* rightNeighbor()    const { return right_; }

    float lateralCentre(int totalLanes) const {
        return (laneIndex_ - (totalLanes - 1) * 0.5f) * WIDTH;
    }

    void addVehicle(std::unique_ptr<Vehicle> v) {
        v->setLaneIndex(laneIndex_);
        vehicles_.push_back(std::move(v));
        sortVehicles();
    }

    std::unique_ptr<Vehicle> removeVehicle(int vehicleId) {
        for (auto it = vehicles_.begin(); it != vehicles_.end(); ++it) {
            if ((*it)->id() == vehicleId) {
                auto v = std::move(*it);
                vehicles_.erase(it);
                return v;
            }
        }
        return nullptr;
    }

    struct LCRequest { int vehicleId; int direction; };

    std::vector<LCRequest> step(float dt, const Vehicle* ghostLeader = nullptr) {
        sortVehicles();
        std::vector<LCRequest> requests;

        for (size_t i = 0; i < vehicles_.size(); ++i) {
            const Vehicle* leader = (i > 0) ? vehicles_[i-1].get() : ghostLeader;
            vehicles_[i]->update(dt, leader);

            if (!vehicles_[i]->isChangingLane()) {
                const Vehicle* follower = (i + 1 < vehicles_.size())
                                         ? vehicles_[i+1].get() : nullptr;

                const Vehicle* leftLeader    = left_  ? left_->nearestLeaderTo(*vehicles_[i])    : nullptr;
                const Vehicle* leftFollower  = left_  ? left_->nearestFollowerTo(*vehicles_[i])  : nullptr;
                const Vehicle* rightLeader   = right_ ? right_->nearestLeaderTo(*vehicles_[i])   : nullptr;
                const Vehicle* rightFollower = right_ ? right_->nearestFollowerTo(*vehicles_[i]) : nullptr;

                const Vehicle* effLeftLeader    = (laneIndex_ > 0)             ? leftLeader    : nullptr;
                const Vehicle* effLeftFollower  = (laneIndex_ > 0)             ? leftFollower  : nullptr;
                const Vehicle* effRightLeader   = (laneIndex_ < maxLaneIndex_) ? rightLeader   : nullptr;
                const Vehicle* effRightFollower = (laneIndex_ < maxLaneIndex_) ? rightFollower : nullptr;

                auto decision = vehicles_[i]->evaluateMOBIL(
                    vehicles_[i]->acceleration(),
                    follower,
                    effLeftLeader, effLeftFollower,
                    effRightLeader, effRightFollower);

                if (decision.direction != 0)
                    requests.push_back(LCRequest{ vehicles_[i]->id(), decision.direction });
            }
        }
        return requests;
    }

    size_t vehicleCount() const { return vehicles_.size(); }
    const std::vector<std::unique_ptr<Vehicle>>& vehicles() const { return vehicles_; }

    void printAll() const {
        for (const auto& v : vehicles_) v->printState();
    }

    const Vehicle* firstVehicle() const {
        return vehicles_.empty() ? nullptr : vehicles_.front().get();
    }

    const Vehicle* lastVehicle() const {
        return vehicles_.empty() ? nullptr : vehicles_.back().get();
    }

    const Vehicle* nearestLeaderTo(const Vehicle& v) const {
        for (const auto& u : vehicles_) {
            if (u->position() > v.position() && u->id() != v.id())
                return u.get();
        }
        return nullptr;
    }

    const Vehicle* nearestFollowerTo(const Vehicle& v) const {
        const Vehicle* best = nullptr;
        for (const auto& u : vehicles_) {
            if (u->position() < v.position() && u->id() != v.id()) {
                if (!best || u->position() > best->position())
                    best = u.get();
            }
        }
        return best;
    }

private:
    std::vector<std::unique_ptr<Vehicle>> vehicles_;
    int   laneIndex_    = 0;
    int   maxLaneIndex_ = 0;
    Lane* left_  = nullptr;
    Lane* right_ = nullptr;

    void sortVehicles() {
        std::sort(vehicles_.begin(), vehicles_.end(),
            [](const auto& a, const auto& b) {
                return a->position() > b->position();
            });
    }
};

// ------------------------------------------------------------
// GhostVehicle
// Wraps a real vehicle from the next segment, placing it at a
// virtual position past the end of the current segment so that
// IDM can compute correct cross-segment gaps.
// ------------------------------------------------------------
class GhostVehicle : public Vehicle {
public:
    GhostVehicle(const Vehicle& real, float segmentLength)
        : Vehicle(segmentLength + real.position(), real.speed(), real.personality())
        , typeName_(real.typeName())
        , vehLength_(real.vehicleLength())
    {}

    float       vehicleLength()    const override { return vehLength_; }
    float       physicalMaxSpeed() const override { return 60.f; }
    std::string typeName()         const override { return typeName_; }

private:
    std::string typeName_;
    float       vehLength_ = 4.5f;
};
