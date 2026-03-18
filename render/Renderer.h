#pragma once
#include <SFML/Graphics.hpp>
#include "../road/RoadNetwork.h"
#include "../road/Lane.h"
#include "../core/TrafficManager.h"
#include "Camera.h"

// ------------------------------------------------------------
// Renderer
// Draws a RoadNetwork (curved multi-lane roads + vehicles).
// Falls back to drawing a single Lane on a straight road if
// no RoadNetwork is provided (phase-1 compatibility).
//
// Vehicle fill    = speed  (green → red)
// Vehicle outline = personality aggression (green → red)
// ------------------------------------------------------------
class Renderer {
public:
    Renderer(sf::RenderWindow& window);

    // Draw with full road network
    void draw(const RoadNetwork& network, float simTime, bool paused,
              Camera& camera, const TrafficManager& traffic);

    // Handle a mouse click in window coordinates — selects a vehicle
    void handleClick(const RoadNetwork& network, sf::Vector2i mousePixel,
                     const sf::RenderWindow& window, const Camera& camera);

    // Deselect
    void clearSelection() { selectedId_ = -1; }

    // Returns world position of selected vehicle, or {-1,-1} if none
    sf::Vector2f getSelectedWorldPos(const RoadNetwork& network) const;

    // Phase-1 fallback: single lane, straight road
    void drawStraight(const Lane& lane, float laneLength,
                      float simTime, bool paused, Camera& camera);

private:
    sf::RenderWindow& window_;
    sf::Font          font_;
    bool              fontLoaded_;

    static constexpr float METERS_TO_PX = 3.0f;

    sf::Color speedColor(float speed, float maxSpeed) const;
    sf::Color aggrColor(float aggression) const;

    void drawRoad(const Road& road);
    void drawVehiclesOnRoad(const Road& road);
    void drawHUD(const RoadNetwork& network, float simTime, bool paused,
                 const TrafficManager& traffic);
    void drawLegend();
    void drawVehicleInfo(const Vehicle& v);

    int selectedId_ = -1;   // id of clicked vehicle, -1 = none

    // Straight-road helpers
    static constexpr float LANE_Y     = 300.f;
    static constexpr float LANE_W     = 40.f;
    void drawStraightRoad(float length, int numLanes);
    void drawVehicleStraight(const Vehicle& v, int laneIdx, int totalLanes, float length);
};
