#pragma once
#include <random>
#include <algorithm>

// ------------------------------------------------------------
// Personality
// Holds all the Intelligent Driver Model (IDM) parameters for
// a single driver. Tweak these to get different behaviors —
// and variation across the fleet is what produces phantom jams.
// ------------------------------------------------------------
struct Personality {

    // --- IDM core parameters ---

    float desiredSpeed;         // v0  — cruising target speed (m/s)
    float maxAcceleration;      // a   — how hard they'll accelerate (m/s²)
    float comfortDeceleration;  // b   — preferred braking, NOT emergency (m/s²)
    float minJamGap;            // s0  — bumper-to-bumper gap at standstill (m)
    float desiredTimeHeadway;   // T   — seconds of following gap they want
    float reactionDelay;        // seconds before responding to leader change
                                //       (implemented as a simple lag in update)

    // --- Behavioral flavor ---

    float aggression;           // 0.0 (timid) – 1.0 (aggressive)
                                // scales desired headway down and desired speed up

    float leftLaneBias;         // 0.0 = stay right (proper lane discipline)
                                // 1.0 = camp left lane regardless of traffic

    float lookaheadTime;        // seconds to project forward when evaluating lanes
                                // aggressive = short (reactive), cautious = long (planful)

    float passSpeedDelta;       // m/s — minimum speed loss vs desired before considering
                                // a left-lane pass. High = very tolerant, low = impatient

    float exitEagerness;        // 0.0 = merges to exit lane at last moment
                                // 1.0 = moves right very early when approaching exit
                                // Typical: aggressive=0.7, cautious=0.1

    // --- Preset factory methods ---

    // A reasonable average driver
    static Personality standard() {
        return {
            /* desiredSpeed         */ 33.0f,
            /* maxAcceleration      */ 1.4f,
            /* comfortDeceleration  */ 2.0f,
            /* minJamGap            */ 2.0f,
            /* desiredTimeHeadway   */ 1.5f,
            /* reactionDelay        */ 0.8f,
            /* aggression           */ 0.5f,
            /* leftLaneBias         */ 0.3f,
            /* lookaheadTime        */ 6.0f,
            /* passSpeedDelta       */ 2.2f,
            /* exitEagerness        */ 0.5f
        };
    }

    static Personality aggressive() {
        return {
            /* desiredSpeed         */ 40.0f,
            /* maxAcceleration      */ 2.5f,
            /* comfortDeceleration  */ 3.0f,
            /* minJamGap            */ 1.0f,
            /* desiredTimeHeadway   */ 0.8f,
            /* reactionDelay        */ 0.3f,
            /* aggression           */ 0.9f,
            /* leftLaneBias         */ 0.75f,
            /* lookaheadTime        */ 3.0f,   // reactive, short horizon
            /* passSpeedDelta       */ 1.0f,   // impatient — passes at slightest slowdown
            /* exitEagerness        */ 0.3f    // cuts across at last minute
        };
    }

    static Personality cautious() {
        return {
            /* desiredSpeed         */ 25.0f,
            /* maxAcceleration      */ 0.8f,
            /* comfortDeceleration  */ 1.2f,
            /* minJamGap            */ 4.0f,
            /* desiredTimeHeadway   */ 2.5f,
            /* reactionDelay        */ 1.4f,
            /* aggression           */ 0.1f,
            /* leftLaneBias         */ 0.05f,
            /* lookaheadTime        */ 10.0f,  // plans well ahead
            /* passSpeedDelta       */ 4.0f,   // very tolerant, rarely passes
            /* exitEagerness        */ 0.8f    // moves right early, plans ahead
        };
    }

    static Personality random(unsigned int seed = std::random_device{}()) {
        std::mt19937 rng(seed);

        auto gauss = [&](float mean, float stddev) -> float {
            std::normal_distribution<float> dist(mean, stddev);
            return std::max(0.01f, dist(rng));
        };

        float agg  = std::clamp(gauss(0.5f, 0.2f), 0.0f, 1.0f);
        float bias = std::clamp(gauss(agg * 0.6f, 0.2f), 0.0f, 1.0f);

        // Aggressive drivers have shorter lookahead and lower pass threshold
        // Cautious drivers plan further ahead and need more provocation to pass
        float lookahead   = gauss(8.0f - agg * 5.0f, 1.0f);   // 3–8s range
        float passDelta   = gauss(3.5f - agg * 2.5f, 0.5f);   // 1–3.5 m/s range

        return {
            /* desiredSpeed         */ gauss(30.0f, 4.0f),
            /* maxAcceleration      */ gauss(1.4f,  0.3f),
            /* comfortDeceleration  */ gauss(2.0f,  0.5f),
            /* minJamGap            */ gauss(2.0f,  0.4f),
            /* desiredTimeHeadway   */ gauss(1.5f,  0.4f),
            /* reactionDelay        */ gauss(0.8f,  0.25f),
            /* aggression           */ agg,
            /* leftLaneBias         */ bias,
            /* lookaheadTime        */ std::clamp(lookahead, 2.0f, 12.0f),
            /* passSpeedDelta       */ std::clamp(passDelta, 0.5f, 5.0f),
            /* exitEagerness        */ std::clamp(gauss(0.5f, 0.2f), 0.0f, 1.0f)
        };
    }
};
