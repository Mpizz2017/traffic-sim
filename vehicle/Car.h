#pragma once
#include "Vehicle.h"

// ------------------------------------------------------------
// Car  — standard passenger vehicle
// ------------------------------------------------------------
class Car : public Vehicle {
public:
    Car(float startPosition, float startSpeed, Personality p = Personality::random())
        : Vehicle(startPosition, startSpeed, p) {}

    float vehicleLength()    const override { return 4.5f;  }  // meters
    float physicalMaxSpeed() const override { return 55.0f; }  // ~200 km/h
    std::string typeName()   const override { return "Car";  }
};
