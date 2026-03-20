#pragma once
#include "Personality.h"
#include "../core/SimConfig.h"
#include <string>
#include <deque>

// ------------------------------------------------------------
// Vehicle  (abstract base)
//
// Subclasses define the physical constants (length, max speed,
// etc.). This base handles all IDM motion logic so every
// vehicle type gets phantom-jam behavior for free.
// ------------------------------------------------------------
class Vehicle {
public:
    explicit Vehicle(float startPosition, float startSpeed, Personality p);
    virtual ~Vehicle() = default;

    // --- Physical constants — override in subclasses ---
    virtual float vehicleLength()   const = 0;   // bumper-to-bumper length (m)
    virtual float physicalMaxSpeed()const = 0;   // hard cap from vehicle type (m/s)
    virtual std::string typeName()  const = 0;

    // --- Simulation step ---
    // leader == nullptr means free road (no car ahead)
    void update(float dt, const Vehicle* leader);

    // --- State accessors ---
    float position()     const { return pos_; }
    float speed()        const { return speed_; }
    float acceleration() const { return accel_; }
    int   id()           const { return id_; }

    const Personality& personality() const { return personality_; }

    // Gap from this vehicle's front bumper to the leader's rear bumper
    float gapTo(const Vehicle* leader) const;

    // --- Decision state snapshot ---
    // Updated every tick so the renderer can display live diagnostics
    struct DecisionState {
        float gapToLeader      = 0.f;   // metres
        float leaderSpeed      = 0.f;   // m/s
        float desiredGap       = 0.f;   // IDM s* (metres)
        float freeRoadAccel    = 0.f;   // what accel would be with no leader
        float interactionAccel = 0.f;   // penalty from following leader
        int   lcDirection      = 0;     // last MOBIL result: -1/0/+1
        float lcGainLeft       = 0.f;
        float lcGainRight      = 0.f;
        bool  isSafe           = true;  // false if emergency braking
    };

    const DecisionState& decisionState() const { return decision_; }

    // Debug dump
    void printState() const;

    // --- Lane state ---
    int   laneIndex()          const { return laneIndex_; }
    float lateralOffset()      const { return lateralOffset_; }  // meters, 0 = lane centre
    bool  isChangingLane()     const { return laneChangeCooldown_ > 0.f; }
    void  setLaneIndex(int i)        { laneIndex_ = i; }

    // Reset to a new position/speed — used when entering a new road segment
    void resetPosition(float pos, float spd) {
        pos_   = pos;
        speed_ = spd;
        accel_ = 0.f;
        perceptionBuffer_.clear();
        laneChangeCooldown_ = 3.f;
    }

    // --- Exit routing ---
    void  assignExit(long long exitRoadEndNode) { exitNodeId_ = exitRoadEndNode; }
    void  clearExit()                           { exitNodeId_ = 0; }
    bool  hasExit()          const { return exitNodeId_ != 0; }
    long long exitNodeId()   const { return exitNodeId_; }

    // Distance at which vehicle starts moving right for exit (metres)
    float exitPrepDistance() const {
        // Eagerness 1.0 = start 500m early, 0.0 = start 50m early
        return 50.0f + personality_.exitEagerness * 450.0f;
    }
    void tickLateral(float dt);

    // Trigger a visual lane-change animation (+/- laneWidth meters)
    void startLaneChangeAnimation(float lateralDelta, float cooldown = 10.0f);

    // --- MOBIL lane-change evaluation ---
    // Returns the hypothetical IDM acceleration this vehicle would have
    // if following `leader` with the given gap (used for MOBIL math).
    float hypotheticalAccel(float gap, float leaderSpeed) const;

    struct LaneChangeDecision { int direction; };  // -1, 0, +1

    // Evaluate whether to change left (-1) or right (+1) or stay (0).
    // Pass the nearest leader/follower in current lane and both neighbours.
    LaneChangeDecision evaluateMOBIL(
        float myCurrentAccel,
        const Vehicle* currentFollower,
        const Vehicle* leftLeader,   const Vehicle* leftFollower,
        const Vehicle* rightLeader,  const Vehicle* rightFollower) const;

protected:
    float pos_;     // meters along lane from start
    float speed_;   // m/s
    float accel_;   // m/s² (last computed)
    int   laneIndex_          = 0;
    float lateralOffset_      = 0.f;   // meters, animated during lane change
    float laneChangeCooldown_ = 0.f;   // seconds remaining before next change

    Personality   personality_;
    DecisionState decision_;
    long long     exitNodeId_ = 0;

    // Reaction lag buffer: we store the leader state from `reactionDelay`
    // seconds ago and drive off that, not the instantaneous state.
    struct LeaderSnapshot { float gap; float leaderSpeed; float age; };
    std::deque<LeaderSnapshot> perceptionBuffer_;

private:
    // Core IDM acceleration formula
    // gap        — net gap to leader (m)
    // leaderSpd  — leader's current speed (m/s)
    float idmAcceleration(float gap, float leaderSpd) const;

    // Desired dynamic gap (the s* term in IDM)
    float desiredGap(float leaderSpd) const;

    static int nextId_;
    int id_;
};
