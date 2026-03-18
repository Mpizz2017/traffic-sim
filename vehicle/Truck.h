#pragma once
#include "Vehicle.h"

// ------------------------------------------------------------
// Truck  — heavy vehicle
// Longer, slower to accelerate, needs bigger gaps.
// A single truck in a stream is often enough to seed a jam.
// ------------------------------------------------------------
class Truck : public Vehicle {
public:
    Truck(float startPosition, float startSpeed, Personality p = Personality::cautious())
        : Vehicle(startPosition, startSpeed, applyTruckOverrides(p)) {}

    float vehicleLength()    const override { return 16.0f; }  // meters (semi)
    float physicalMaxSpeed() const override { return 30.0f; }  // ~108 km/h
    std::string typeName()   const override { return "Truck"; }

private:
    // Force realistic truck constraints on top of whatever personality was passed in
    static Personality applyTruckOverrides(Personality p) {
        p.maxAcceleration      = std::min(p.maxAcceleration, 0.6f);
        p.comfortDeceleration  = std::min(p.comfortDeceleration, 1.0f);
        p.desiredSpeed         = std::min(p.desiredSpeed, 28.0f);  // ~100 km/h
        p.minJamGap            = std::max(p.minJamGap, 4.0f);
        p.desiredTimeHeadway   = std::max(p.desiredTimeHeadway, 2.0f);
        return p;
    }
};
