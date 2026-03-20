#include "Vehicle.h"
#include "../core/SimConfig.h"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <iomanip>

int Vehicle::nextId_ = 0;

Vehicle::Vehicle(float startPosition, float startSpeed, Personality p)
    : pos_(startPosition)
    , speed_(startSpeed)
    , accel_(0.0f)
    , personality_(p)
    , id_(nextId_++)
{}

// ------------------------------------------------------------
// IDM: desired gap  s*(v, Δv)
//
//   s*(v, Δv) = s0 + v·T + v·Δv / (2·√(a·b))
//
//   s0  = minJamGap          (standstill buffer)
//   T   = desiredTimeHeadway (seconds of following distance)
//   a   = maxAcceleration
//   b   = comfortDeceleration
// ------------------------------------------------------------
float Vehicle::desiredGap(float leaderSpd) const {
    // s0 must be in pixels to match position/gap units
    const float s0 = personality_.minJamGap;  // metres
    const float& T  = personality_.desiredTimeHeadway;
    const float& a  = personality_.maxAcceleration;
    const float& b  = personality_.comfortDeceleration;
    const float  v  = speed_;

    float deltaV = v - leaderSpd;           // positive = approaching
    float sStar  = s0 + v * T
                   + (v * deltaV) / (2.0f * std::sqrt(a * b));

    return std::max(s0, sStar);             // never less than jam gap
}

// ------------------------------------------------------------
// IDM: acceleration
//
//   a_IDM = a · [ 1 − (v/v0)^δ − (s*/s)² ]
//
//   v0 = desiredSpeed
//   δ  = 4 (standard IDM exponent)
//   s  = actual gap to leader
//
// When leader == nullptr (free road), s → ∞ so the s* term
// vanishes and the vehicle just accelerates toward v0.
// ------------------------------------------------------------
float Vehicle::idmAcceleration(float gap, float leaderSpd) const {
    const float& v0 = personality_.desiredSpeed;
    const float& a  = personality_.maxAcceleration;
    const float  v  = speed_;
    const float  delta = 4.0f;

    // Effective desired speed: aggression nudges it up a little
    float effectiveV0 = v0 * (1.0f + personality_.aggression * 0.1f);
    effectiveV0 = std::min(effectiveV0, physicalMaxSpeed());

    float freeRoadTerm = std::pow(v / effectiveV0, delta);

    float interactionTerm = 0.0f;
    if (gap > 0.0f) {
        float sStar = desiredGap(leaderSpd);
        interactionTerm = std::pow(sStar / gap, 2.0f);
    }

    float rawAccel = a * (1.0f - freeRoadTerm - interactionTerm);

    // Clamp: allow up to 4x comfort decel for emergency situations
    return std::clamp(rawAccel, -4.0f * personality_.comfortDeceleration, a);
}

// ------------------------------------------------------------
// update()
//
// Called once per simulation tick.
//   1. Push current leader observation into the perception buffer
//   2. Pull the observation from `reactionDelay` seconds ago
//   3. Run IDM on that delayed perception
//   4. Integrate speed and position (semi-implicit Euler)
// ------------------------------------------------------------
void Vehicle::update(float dt, const Vehicle* leader) {

    // --- Build the delayed perception ---
    float observedGap   = 1e6f;  // effectively infinite (free road)
    float observedSpeed = personality_.desiredSpeed;

    if (leader) {
        observedGap   = gapTo(leader);
        observedSpeed = leader->speed();
    }

    // Push new snapshot
    perceptionBuffer_.push_back({ observedGap, observedSpeed, 0.0f });

    // Age all entries
    for (auto& snap : perceptionBuffer_) snap.age += dt;

    // Pop snapshots older than our reaction delay
    while (perceptionBuffer_.size() > 1
           && perceptionBuffer_.front().age > personality_.reactionDelay) {
        perceptionBuffer_.pop_front();
    }

    // Use the oldest remaining snapshot (closest to reactionDelay ago)
    const auto& percept = perceptionBuffer_.front();

    // --- Choose gap source for IDM ---
    // When closing speed is high, delayed perception causes dangerous late braking.
    // If real gap is significantly smaller than perceived gap, use real gap instead.
    float idmGap = percept.gap;
    float idmLeaderSpd = percept.leaderSpeed;

    if (leader) {
        float realGap = gapTo(leader);
        float closingSpeed = speed_ - leader->speed();

        // If we're closing fast AND real gap is smaller than perceived, use real data
        if (closingSpeed > 2.0f && realGap < percept.gap) {
            // Blend: the faster we're closing the more we trust real data
            float urgency = std::clamp(closingSpeed / 15.0f, 0.0f, 1.0f);
            idmGap      = percept.gap * (1.0f - urgency) + realGap * urgency;
            idmLeaderSpd = percept.leaderSpeed * (1.0f - urgency) + leader->speed() * urgency;
        }
    }

    // --- IDM acceleration ---
    accel_ = idmAcceleration(idmGap, idmLeaderSpd);

    // --- Real-time emergency override ---
    // Use speed-based stopping distance so fast vehicles brake early enough.
    if (leader) {
        float realGap     = gapTo(leader);
        float maxDecel    = 8.0f;  // hard cap — real panic stop regardless of personality
        // Stopping distance at current speed + 1.5s reaction buffer
        float stopDist    = (speed_ * speed_) / (2.0f * maxDecel)
                          + speed_ * 1.5f;
        float critGap     = personality_.minJamGap;

        if (realGap < critGap) {
            accel_ = -maxDecel;
        } else if (realGap < stopDist + critGap) {
            float t = (realGap - critGap) / stopDist;
            float emergAccel = -maxDecel;
            float blended = emergAccel + t * (accel_ - emergAccel);
            accel_ = std::min(accel_, blended);
        }
    }

    // --- Capture decision state for diagnostics ---
    decision_.gapToLeader      = idmGap;
    decision_.leaderSpeed      = idmLeaderSpd;
    decision_.desiredGap       = desiredGap(idmLeaderSpd);
    decision_.isSafe           = accel_ > -personality_.comfortDeceleration * 1.8f;
    {
        // Decompose accel into free-road vs interaction terms for display
        const float v  = speed_;
        const float v0 = personality_.desiredSpeed;
        decision_.freeRoadAccel    = personality_.maxAcceleration
                                   * (1.f - std::pow(v / std::max(v0, 0.01f), 4.f));
        decision_.interactionAccel = accel_ - decision_.freeRoadAccel;
    }

    // --- Semi-implicit Euler integration ---
    speed_ = std::max(0.0f, speed_ + accel_ * dt);  // no reversing
    pos_  += speed_ * dt;

    // --- Hard overlap prevention ---
    if (leader) {
        float minAllowed = leader->position()
                         - leader->vehicleLength() / 2.0f
                         - vehicleLength() / 2.0f
                         - 0.1f;
        if (pos_ > minAllowed) {
            pos_   = minAllowed;
            speed_ = std::min(speed_, leader->speed());
            accel_ = std::min(accel_, 0.0f);
        }
    }

    tickLateral(dt);
}

// ------------------------------------------------------------
void Vehicle::tickLateral(float dt) {
    if (laneChangeCooldown_ > 0.f) laneChangeCooldown_ -= dt;
    // Ease lateralOffset_ back to 0
    float ease = std::exp(-dt * 3.0f);
    lateralOffset_ *= ease;
    if (std::abs(lateralOffset_) < 0.01f) lateralOffset_ = 0.f;
}

void Vehicle::startLaneChangeAnimation(float lateralDelta, float cooldown) {
    lateralOffset_      = lateralDelta;
    laneChangeCooldown_ = cooldown;
}

// ------------------------------------------------------------
// Public wrapper so MOBIL can probe hypothetical scenarios
float Vehicle::hypotheticalAccel(float gap, float leaderSpeed) const {
    return idmAcceleration(gap, leaderSpeed);
}

// ------------------------------------------------------------
// MOBIL lane-change model
//
//   Incentive criterion:
//     (accel_new_self - accel_old_self)
//     - p * (accel_new_follower - accel_old_follower)  > threshold
//
//   Safety criterion:
//     accel_new_follower  >=  -b_safe
// ------------------------------------------------------------
Vehicle::LaneChangeDecision Vehicle::evaluateMOBIL(
    float myCurrentAccel,
    const Vehicle* currentFollower,
    const Vehicle* leftLeader,   const Vehicle* leftFollower,
    const Vehicle* rightLeader,  const Vehicle* rightFollower) const
{
    if (laneChangeCooldown_ > 0.f) return {0};

    constexpr float POLITENESS      = 0.3f;
    constexpr float THRESHOLD       = 0.8f;
    constexpr float B_SAFE          = 4.0f;
    constexpr float LARGE_GAP       = 1e4f;
    constexpr float MIN_RIGHT_GAIN  = 0.5f;

    // These now come from personality — every driver is different
    const float LOOKAHEAD_T     = personality_.lookaheadTime;
    const float MIN_SPEED_DELTA = personality_.passSpeedDelta;

    const float bias = personality_.leftLaneBias;

    // --- Lookahead: project speed in a given lane LOOKAHEAD_T seconds forward ---
    auto projectedSpeed = [&](float gap, float leaderSpd) -> float {
        float v  = speed_;
        float g  = gap;
        float dt = 0.5f;
        for (float t = 0.f; t < LOOKAHEAD_T; t += dt) {
            float a = idmAcceleration(g, leaderSpd);
            v = std::max(0.f, v + a * dt);
            g = std::max(0.5f, g + (leaderSpd - v) * dt);
        }
        return v;
    };

    // Current lane projected speed (use freshest perception snapshot)
    float curGap = LARGE_GAP, curLeaderSpd = personality_.desiredSpeed;
    if (!perceptionBuffer_.empty()) {
        curGap       = perceptionBuffer_.back().gap;
        curLeaderSpd = perceptionBuffer_.back().leaderSpeed;
    }
    float projCurSpd = projectedSpeed(curGap, curLeaderSpd);
    float speedLoss  = personality_.desiredSpeed - projCurSpd;

    // Only consider moving LEFT if we're genuinely losing meaningful speed
    bool worthPassingLeft = speedLoss > MIN_SPEED_DELTA;

    auto evalDirection = [&](const Vehicle* newLeader, const Vehicle* newFollower,
                              int direction) -> float {
        float newLeaderGap = newLeader ? gapTo(newLeader) : LARGE_GAP;
        float newLeaderSpd = newLeader ? newLeader->speed() : personality_.desiredSpeed;

        // Hard gap acceptance: need room to physically fit plus a safe buffer
        // Use 2x vehicle length as minimum to ensure comfortable merge
        float minAcceptGap = vehicleLength() + personality_.minJamGap * 2.0f;
        if (newLeader && newLeaderGap < minAcceptGap) return -1e9f;

        // Also check gap behind: new follower must have room to adjust
        float followerGap = newFollower ? newFollower->gapTo(this) : LARGE_GAP;
        float minFollowerGap = vehicleLength() + personality_.minJamGap * 1.5f;
        if (newFollower && followerGap < minFollowerGap) return -1e9f;

        float myNewAccel       = hypotheticalAccel(newLeaderGap, newLeaderSpd);
        float followerOldAccel = newFollower ? newFollower->acceleration() : 0.f;
        float followerNewAccel = 0.f;
        if (newFollower) {
            followerNewAccel = newFollower->hypotheticalAccel(followerGap, speed_);
        }
        if (followerNewAccel < -B_SAFE) return -1e9f;

        // Lookahead gain: projected speed difference between new and current lane
        float projNewSpd      = projectedSpeed(newLeaderGap, newLeaderSpd);
        float lookaheadGain   = projNewSpd - projCurSpd;

        // Instantaneous MOBIL term
        float instantGain = (myNewAccel - myCurrentAccel)
                          - POLITENESS * (followerNewAccel - followerOldAccel);

        // Blend: weight lookahead more than snapshot
        float gain = instantGain * 0.3f + lookaheadGain * 0.7f;

        if (direction == -1) {
            if (!worthPassingLeft) return -1e9f;  // not blocked enough to pass
            gain += bias * 0.6f;
        } else {
            bool rightClear = !newLeader || (newLeader->speed() >= speed_ * 0.97f);
            if (!rightClear) return -1e9f;
            gain += (1.f - bias) * 0.6f;
            if (gain < MIN_RIGHT_GAIN) return -1e9f;
        }
        return gain;
    };

    float gainLeft  = (laneIndex_ > 0)              ? evalDirection(leftLeader,  leftFollower,  -1) : -1e9f;
    float gainRight = (rightLeader || rightFollower) ? evalDirection(rightLeader, rightFollower, +1) : -1e9f;

    const_cast<Vehicle*>(this)->decision_.lcGainLeft  = gainLeft  > -1e8f ? gainLeft  : 0.f;
    const_cast<Vehicle*>(this)->decision_.lcGainRight = gainRight > -1e8f ? gainRight : 0.f;

    int dir = 0;
    if (gainLeft  > gainRight && gainLeft  > THRESHOLD) dir = -1;
    if (gainRight > gainLeft  && gainRight > THRESHOLD) dir =  1;

    // Exit prep override: if vehicle has an exit assigned and is within
    // prep distance, force a right-lane bias regardless of MOBIL gains
    if (hasExit() && laneIndex_ > 0) {
        // We don't know distance to exit here, but we can use laneIndex:
        // if not in rightmost lane, add a strong right bias
        // The actual distance check happens in RoadNetwork routing
        float exitBias = personality_.exitEagerness * 1.5f;
        if (gainRight + exitBias > THRESHOLD) dir = 1;
    }
    const_cast<Vehicle*>(this)->decision_.lcDirection = dir;
    return {dir};
}

// ------------------------------------------------------------
float Vehicle::gapTo(const Vehicle* leader) const {
    if (!leader) return 1e6f;
    // Positions are in pixels, vehicleLength() is in metres — convert to pixels
    float leaderRear = leader->position() - leader->vehicleLength() / 2.0f;
    float ourFront   = pos_ + vehicleLength() / 2.0f;
    return std::max(0.01f, leaderRear - ourFront);
}

// ------------------------------------------------------------
void Vehicle::printState() const {
    std::cout << std::fixed << std::setprecision(2)
              << "[" << typeName() << " #" << id_ << "]"
              << "  pos: "   << std::setw(8) << pos_   << " m"
              << "  spd: "   << std::setw(6) << speed_ * 3.6f << " km/h"
              << "  accel: " << std::setw(6) << accel_ << " m/s²"
              << "\n";
}
