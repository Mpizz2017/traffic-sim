#include "Renderer.h"
#include "../core/SimConfig.h"
#include <sstream>
#include <iomanip>
#include <cmath>
#include <algorithm>

Renderer::Renderer(sf::RenderWindow& window)
    : window_(window), fontLoaded_(false)
{
    for (const auto& path : {
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
            "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
            "/usr/share/fonts/truetype/ubuntu/Ubuntu-R.ttf" }) {
        if (font_.loadFromFile(path)) { fontLoaded_ = true; break; }
    }
}

sf::Color Renderer::speedColor(float speed, float maxSpeed) const {
    float t = std::clamp(speed / maxSpeed, 0.f, 1.f);
    sf::Uint8 r, g;
    if (t < 0.5f) { r = 220; g = static_cast<sf::Uint8>(t * 2.f * 220); }
    else { r = static_cast<sf::Uint8>((1.f - (t - 0.5f) * 2.f) * 220); g = 200; }
    return sf::Color(r, g, 40, 230);
}

sf::Color Renderer::aggrColor(float agg) const {
    sf::Uint8 r = static_cast<sf::Uint8>(agg * 255);
    sf::Uint8 g = static_cast<sf::Uint8>((1.f - agg) * 220);
    return sf::Color(r, g, 30, 230);
}

// ---------------------------------------------------------------
// Draw a curved road (polyline → thick polygon per lane)
// ---------------------------------------------------------------
void Renderer::drawRoad(const Road& road) {
    const auto& pts = road.points();
    if (pts.size() < 2) return;

    int   nLanes = road.numLanes();
    bool  isRamp = road.isRamp;

    float totalW  = nLanes * Lane::WIDTH * METERS_TO_PX;
    float halfW   = totalW / 2.f;

    // Ramps are narrower visually and use a slightly lighter tarmac
    sf::Color tarmacCol = isRamp ? sf::Color(70, 70, 78) : sf::Color(50, 52, 58);

    sf::VertexArray strip(sf::TriangleStrip);

    // Scale metre coords to pixels for rendering
    auto toScreen = [](sf::Vector2f p) -> sf::Vector2f {
        return { p.x * METERS_TO_PX, p.y * METERS_TO_PX };
    };

    auto pushQuad = [&](sf::Vector2f a, sf::Vector2f b) {
        a = toScreen(a); b = toScreen(b);
        sf::Vector2f dir = b - a;
        float len = std::sqrt(dir.x*dir.x + dir.y*dir.y);
        if (len < 0.001f) return;
        sf::Vector2f perp = sf::Vector2f(-dir.y, dir.x) / len;

        strip.append({ a + perp * halfW, tarmacCol });
        strip.append({ a - perp * halfW, tarmacCol });
        strip.append({ b + perp * halfW, tarmacCol });
        strip.append({ b - perp * halfW, tarmacCol });
    };

    for (size_t i = 0; i + 1 < pts.size(); ++i)
        pushQuad(pts[i], pts[i+1]);
    window_.draw(strip);


    // Lane dividers
    for (int lane = 1; lane < nLanes; ++lane) {
        float offset = (lane - nLanes * 0.5f) * Lane::WIDTH * METERS_TO_PX;
        sf::VertexArray line(sf::LineStrip);
        for (size_t i = 0; i + 1 < pts.size(); ++i) {
            sf::Vector2f dir = toScreen(pts[i+1]) - toScreen(pts[i]);
            float len = std::sqrt(dir.x*dir.x + dir.y*dir.y);
            if (len < 0.001f) continue;
            sf::Vector2f perp(-dir.y / len, dir.x / len);
            bool isCentre = (lane == nLanes / 2);
            sf::Color col = isCentre ? sf::Color(220, 200, 80, 160)
                                     : sf::Color(200, 200, 200, 80);
            line.append({ toScreen(pts[i]) + perp * offset, col });
        }
        window_.draw(line);
    }

    // Debug label for ramps — show classification at midpoint
    if (isRamp && fontLoaded_ && pts.size() >= 2) {
        size_t mid = pts.size() / 2;
        sf::Vector2f midPt = { pts[mid].x * METERS_TO_PX, pts[mid].y * METERS_TO_PX };

        std::string label;
        sf::Color   labelCol;
        if (road.rampType == Road::RampType::ONRAMP) {
            label    = "ON";
            labelCol = sf::Color(80, 220, 80, 220);
        } else if (road.rampType == Road::RampType::OFFRAMP) {
            label    = "OFF";
            labelCol = sf::Color(220, 80, 80, 220);
        } else if (road.rampType == Road::RampType::MERGE) {
            label    = "MERGE";
            labelCol = sf::Color(255, 200, 80, 220);
        } else {
            label    = "RAMP";
            labelCol = sf::Color(220, 220, 80, 180);
        }

        sf::Text lbl(label, font_, 11);
        lbl.setFillColor(labelCol);
        lbl.setOutlineColor(sf::Color(0,0,0,180));
        lbl.setOutlineThickness(1.f);
        lbl.setOrigin(lbl.getLocalBounds().width / 2.f, 6.f);
        lbl.setPosition(midPt);
        window_.draw(lbl);
    }
    sf::Color edgeCol = isRamp ? sf::Color(200, 180, 60, 180)
                               : sf::Color(230, 230, 230, 140);
    for (int side : {-1, 1}) {
        float offset = side * halfW;
        sf::VertexArray edge(sf::LineStrip);
        for (auto& p : pts)
            edge.append({ toScreen(p), edgeCol });
        // Offset each point
        for (size_t i = 0; i < edge.getVertexCount(); ++i) {
            size_t j = (i + 1 < pts.size()) ? i : i - 1;
            sf::Vector2f dir = toScreen(pts[std::min(j+1,pts.size()-1)]) - toScreen(pts[j]);
            float len = std::sqrt(dir.x*dir.x + dir.y*dir.y);
            if (len > 0.001f) {
                sf::Vector2f perp(-dir.y/len, dir.x/len);
                edge[i].position = toScreen(pts[i]) + perp * offset;
            }
        }
        window_.draw(edge);
    }
}

// ---------------------------------------------------------------
// Draw vehicles on a curved road
// ---------------------------------------------------------------
void Renderer::drawVehiclesOnRoad(const Road& road) {
    const float maxSpd = 33.f;

    for (const auto& lane : road.lanes()) {
        for (const auto& v : lane->vehicles()) {
            sf::Vector2f posM = road.worldPosition(
                v->position(), v->laneIndex(), v->lateralOffset());
            sf::Vector2f pos = { posM.x * METERS_TO_PX, posM.y * METERS_TO_PX };

            float heading = road.headingAt(v->position());
            float pw = v->vehicleLength() * METERS_TO_PX * VEHICLE_DRAW_SCALE;
            float physW = (v->typeName() == "Truck") ? 2.5f : 2.0f;
            float ph    = physW * METERS_TO_PX * VEHICLE_DRAW_SCALE;
            // Clamp so vehicle never overflows its lane visually
            ph = std::min(ph, Lane::WIDTH * METERS_TO_PX * 0.85f);

            sf::RectangleShape rect({ pw, ph });
            rect.setOrigin(pw / 2.f, ph / 2.f);
            rect.setPosition(pos);
            rect.setRotation(heading * 180.f / M_PI);
            rect.setFillColor(speedColor(v->speed(), maxSpd));
            rect.setOutlineColor(aggrColor(v->personality().aggression));
            rect.setOutlineThickness((v->typeName() == "Truck") ? 3.f : 1.8f);
            window_.draw(rect);

            // Highlight ring for selected vehicle
            if (v->id() == selectedId_) {
                sf::CircleShape ring(pw * 0.8f);
                ring.setOrigin(pw * 0.8f, pw * 0.8f);
                ring.setPosition(pos);
                ring.setFillColor(sf::Color::Transparent);
                ring.setOutlineColor(sf::Color(255, 255, 255, 200));
                ring.setOutlineThickness(2.5f);
                window_.draw(ring);
            }

            // Speed label
            if (fontLoaded_) {
                std::ostringstream ss;
                ss << std::fixed << std::setprecision(0) << v->speed() * 3.6f;
                sf::Text lbl(ss.str(), font_, 9);
                lbl.setFillColor(sf::Color::White);
                lbl.setOrigin(lbl.getLocalBounds().width / 2.f, 5.f);
                lbl.setPosition(pos + sf::Vector2f(0.f, -ph / 2.f - 12.f));
                window_.draw(lbl);
            }
        }
    }
}

// ---------------------------------------------------------------
// Full network draw
// ---------------------------------------------------------------
void Renderer::draw(const RoadNetwork& network, float simTime, bool paused, Camera& camera, const TrafficManager& traffic) {
    camera.apply(window_);
    for (const auto& road : network.roads()) {
        drawRoad(*road);
        drawVehiclesOnRoad(*road);
    }
    camera.applyUI(window_);
    drawHUD(network, simTime, paused, traffic);
    drawLegend();

    // Info panel for selected vehicle
    if (selectedId_ >= 0) {
        for (const auto& road : network.roads())
            for (const auto& lane : road->lanes())
                for (const auto& v : lane->vehicles())
                    if (v->id() == selectedId_) { drawVehicleInfo(*v); goto done; }
        selectedId_ = -1;  // vehicle no longer exists
        done:;
    }
}

// ---------------------------------------------------------------
// Straight-road phase-1 fallback
// ---------------------------------------------------------------
void Renderer::drawStraight(const Lane& lane, float laneLength,
                             float simTime, bool paused, Camera& camera) {
    camera.apply(window_);
    drawStraightRoad(laneLength, 1);
    for (const auto& v : lane.vehicles())
        drawVehicleStraight(*v, 0, 1, laneLength);
    camera.applyUI(window_);

    // Minimal HUD
    if (fontLoaded_) {
        std::ostringstream ss;
        ss << "Time: " << std::fixed << std::setprecision(1) << simTime << "s";
        if (paused) ss << "  [PAUSED]";
        sf::Text t(ss.str(), font_, 18);
        t.setFillColor(sf::Color::White);
        t.setPosition(12.f, 10.f);
        window_.draw(t);
    }
    drawLegend();
}

void Renderer::drawStraightRoad(float length, int numLanes) {
    float totalW = numLanes * Lane::WIDTH * METERS_TO_PX;
    sf::RectangleShape road({ length * METERS_TO_PX, totalW });
    road.setFillColor(sf::Color(50, 52, 58));
    road.setPosition(0.f, LANE_Y - totalW / 2.f);
    window_.draw(road);
}

void Renderer::drawVehicleStraight(const Vehicle& v, int laneIdx,
                                    int totalLanes, float /*length*/) {
    float lateral = (laneIdx - (totalLanes - 1) * 0.5f) * Lane::WIDTH * METERS_TO_PX;
    float px = v.position() * METERS_TO_PX;
    float py = LANE_Y + lateral;
    float pw = v.vehicleLength() * METERS_TO_PX * VEHICLE_DRAW_SCALE;
    float physW = (v.typeName() == "Truck") ? 2.5f : 2.0f;
    float ph    = physW * METERS_TO_PX * VEHICLE_DRAW_SCALE;
    ph = std::min(ph, Lane::WIDTH * METERS_TO_PX * 0.85f);

    sf::RectangleShape rect({ pw, ph });
    rect.setOrigin(pw / 2.f, ph / 2.f);
    rect.setPosition(px, py);
    rect.setFillColor(speedColor(v.speed(), 33.f));
    rect.setOutlineColor(aggrColor(v.personality().aggression));
    rect.setOutlineThickness(1.8f);
    window_.draw(rect);
}

// ---------------------------------------------------------------
// Get world position of selected vehicle for camera following
// ---------------------------------------------------------------
sf::Vector2f Renderer::getSelectedWorldPos(const RoadNetwork& network) const {
    if (selectedId_ < 0) return { 1e9f, 1e9f };
    for (const auto& road : network.roads())
        for (const auto& lane : road->lanes())
            for (const auto& v : lane->vehicles())
                if (v->id() == selectedId_) {
                    sf::Vector2f pm = road->worldPosition(v->position(), v->laneIndex(),
                                               v->lateralOffset());
                    return { pm.x * METERS_TO_PX, pm.y * METERS_TO_PX };
                }
    return { 1e9f, 1e9f };
}

// ---------------------------------------------------------------
// Click to select vehicle
// ---------------------------------------------------------------
void Renderer::handleClick(const RoadNetwork& network, sf::Vector2i mousePixel,
                            const sf::RenderWindow& window, const Camera& camera)
{
    sf::Vector2f worldPos = window.mapPixelToCoords(mousePixel, camera.view());
    float bestDist = 60.f;   // pick radius in world pixels (scales with zoom)
    selectedId_    = -1;

    for (const auto& road : network.roads()) {
        for (const auto& lane : road->lanes()) {
            for (const auto& v : lane->vehicles()) {
                sf::Vector2f posM = road->worldPosition(
                    v->position(), v->laneIndex(), v->lateralOffset());
                sf::Vector2f vp = { posM.x * METERS_TO_PX, posM.y * METERS_TO_PX };
                float dx = vp.x - worldPos.x;
                float dy = vp.y - worldPos.y;
                float d  = std::sqrt(dx*dx + dy*dy);
                if (d < bestDist) { bestDist = d; selectedId_ = v->id(); }
            }
        }
    }
}

// ---------------------------------------------------------------
// Vehicle info panel
// ---------------------------------------------------------------
void Renderer::drawVehicleInfo(const Vehicle& v) {
    if (!fontLoaded_) return;

    const auto& p = v.personality();
    const auto& d = v.decisionState();

    // Panel geometry
    float pw = 280.f, ph = 310.f;
    float px = (float)window_.getSize().x - pw - 10.f;
    float py = 100.f;

    // Background
    sf::RectangleShape bg({ pw, ph });
    bg.setPosition(px, py);
    bg.setFillColor(sf::Color(15, 15, 20, 220));
    bg.setOutlineColor(aggrColor(p.aggression));
    bg.setOutlineThickness(2.f);
    window_.draw(bg);

    // Helper to draw a labelled row with an optional bar
    float rowY = py + 10.f;
    auto row = [&](const std::string& label, const std::string& val,
                   float barFill = -1.f, sf::Color barCol = sf::Color::White) {
        sf::Text lbl(label, font_, 12);
        lbl.setFillColor(sf::Color(160, 160, 160));
        lbl.setPosition(px + 8.f, rowY);
        window_.draw(lbl);

        sf::Text valtxt(val, font_, 12);
        valtxt.setFillColor(sf::Color::White);
        valtxt.setPosition(px + 150.f, rowY);
        window_.draw(valtxt);

        if (barFill >= 0.f) {
            sf::RectangleShape track({ 100.f, 5.f });
            track.setPosition(px + 150.f, rowY + 14.f);
            track.setFillColor(sf::Color(50, 50, 50));
            window_.draw(track);
            sf::RectangleShape fill({ std::clamp(barFill, 0.f, 1.f) * 100.f, 5.f });
            fill.setPosition(px + 150.f, rowY + 14.f);
            fill.setFillColor(barCol);
            window_.draw(fill);
            rowY += 10.f;
        }
        rowY += 18.f;
    };

    auto fmt1 = [](float v) {
        std::ostringstream s; s << std::fixed << std::setprecision(1) << v; return s.str();
    };

    // Header
    sf::Text header(v.typeName() + "  #" + std::to_string(v.id()), font_, 14);
    header.setFillColor(aggrColor(p.aggression));
    header.setPosition(px + 8.f, rowY); rowY += 22.f;
    window_.draw(header);

    // Divider
    sf::RectangleShape div({ pw - 16.f, 1.f });
    div.setPosition(px + 8.f, rowY); rowY += 8.f;
    div.setFillColor(sf::Color(60, 60, 60));
    window_.draw(div);

    // --- Live state ---
    row("Speed",       fmt1(v.speed() * 3.6f) + " km/h");
    row("Accel",       fmt1(v.acceleration()) + " m/s²");
    row("Lane",        std::to_string(v.laneIndex()));
    row("Gap to lead", d.gapToLeader > 999.f ? "clear" : fmt1(d.gapToLeader) + " m");
    row("Leader spd",  d.gapToLeader > 999.f ? "—" : fmt1(d.leaderSpeed * 3.6f) + " km/h");
    row("Desired gap", fmt1(d.desiredGap) + " m");
    row("Free accel",  fmt1(d.freeRoadAccel) + " m/s²");
    row("Follow pen.", fmt1(d.interactionAccel) + " m/s²");

    // Divider
    sf::RectangleShape div2({ pw - 16.f, 1.f });
    div2.setPosition(px + 8.f, rowY); rowY += 8.f;
    div2.setFillColor(sf::Color(60, 60, 60));
    window_.draw(div2);

    // --- Personality ---
    row("Aggression",   fmt1(p.aggression * 100.f) + "%",
        p.aggression, sf::Color(220, 80, 40));
    row("Left bias",    fmt1(p.leftLaneBias * 100.f) + "%",
        p.leftLaneBias, sf::Color(80, 140, 220));
    row("Desired spd",  fmt1(p.desiredSpeed * 3.6f) + " km/h",
        p.desiredSpeed / 45.f, sf::Color(80, 200, 80));
    row("Reaction",     fmt1(p.reactionDelay) + " s");
    row("Lookahead",    fmt1(p.lookaheadTime) + " s");
    row("Pass delta",   fmt1(p.passSpeedDelta * 3.6f) + " km/h");
    row("Exit eagerness", fmt1(p.exitEagerness * 100.f) + "%");

    // Show exit assignment
    std::string exitStr = v.hasExit() ? "Yes (node " + std::to_string(v.exitNodeId()) + ")" : "No exit";
    sf::Text exitTxt("Exit: " + exitStr, font_, 12);
    exitTxt.setFillColor(v.hasExit() ? sf::Color(255, 200, 80) : sf::Color(140, 140, 140));
    exitTxt.setPosition(px + 8.f, rowY); rowY += 18.f;
    window_.draw(exitTxt);

    // Divider
    sf::RectangleShape div3({ pw - 16.f, 1.f });
    div3.setPosition(px + 8.f, rowY); rowY += 8.f;
    div3.setFillColor(sf::Color(60, 60, 60));
    window_.draw(div3);

    // --- MOBIL decision ---
    std::string lcStr = "Stay";
    sf::Color   lcCol = sf::Color(160, 160, 160);
    if (d.lcDirection == -1) { lcStr = "← Move Left";  lcCol = sf::Color(80, 200, 255); }
    if (d.lcDirection ==  1) { lcStr = "→ Move Right"; lcCol = sf::Color(255, 200, 80); }
    if (v.isChangingLane())  { lcStr = "Changing...";  lcCol = sf::Color(200, 200, 80); }

    sf::Text lcLabel("MOBIL: " + lcStr, font_, 12);
    lcLabel.setFillColor(lcCol);
    lcLabel.setPosition(px + 8.f, rowY); rowY += 18.f;
    window_.draw(lcLabel);

    row("LC gain left",  fmt1(d.lcGainLeft)  + " m/s²");
    row("LC gain right", fmt1(d.lcGainRight) + " m/s²");
}
void Renderer::drawHUD(const RoadNetwork& network, float simTime, bool paused,
                       const TrafficManager& traffic) {
    if (!fontLoaded_) return;

    std::ostringstream ss;
    ss << "Time: " << std::fixed << std::setprecision(1) << simTime << "s";
    if (paused) ss << "  [PAUSED]";

    sf::Text t(ss.str(), font_, 18);
    t.setFillColor(sf::Color::White);
    t.setPosition(12.f, 10.f);
    window_.draw(t);

    // Vehicles + density
    std::ostringstream cnt;
    cnt << "Vehicles: " << traffic.totalVehicles()
        << "   Density: " << std::fixed << std::setprecision(1)
        << traffic.densityVehPerKmPerLane() << " veh/km/lane"
        << "   Roads: " << network.roadCount();
    sf::Text cntText(cnt.str(), font_, 16);
    cntText.setFillColor(sf::Color(180, 180, 180));
    cntText.setPosition(12.f, 34.f);
    window_.draw(cntText);

    // Density bar (0 = empty, 50 = very dense)
    const float maxDens = 50.f;
    float fill = std::clamp(traffic.densityVehPerKmPerLane() / maxDens, 0.f, 1.f);
    sf::RectangleShape barBg({ 160.f, 8.f });
    barBg.setPosition(12.f, 58.f);
    barBg.setFillColor(sf::Color(50, 50, 50));
    window_.draw(barBg);
    sf::Uint8 br = static_cast<sf::Uint8>(fill * 220);
    sf::Uint8 bg = static_cast<sf::Uint8>((1.f - fill) * 200);
    sf::RectangleShape barFill({ fill * 160.f, 8.f });
    barFill.setPosition(12.f, 58.f);
    barFill.setFillColor(sf::Color(br, bg, 40));
    window_.draw(barFill);

    sf::Text ctrl("WASD: pan   Scroll: zoom   Space: pause",
                  font_, 12);
    ctrl.setFillColor(sf::Color(120, 120, 120));
    ctrl.setPosition(12.f, (float)window_.getSize().y - 24.f);
    window_.draw(ctrl);
}

void Renderer::drawLegend() {
    if (!fontLoaded_) return;
    float lx = (float)window_.getSize().x - 165.f;
    float ly = 12.f;
    const int steps = 60;

    // Speed legend
    sf::Text t1("Fill: Speed", font_, 13);
    t1.setFillColor(sf::Color(200, 200, 200));
    t1.setPosition(lx, ly);
    window_.draw(t1);
    for (int i = 0; i < steps; ++i) {
        sf::RectangleShape b({ 2.f, 12.f });
        b.setPosition(lx + i * 2.f, ly + 18.f);
        b.setFillColor(speedColor((float)i / steps * 33.f, 33.f));
        window_.draw(b);
    }
    sf::Text lo("0", font_, 11); lo.setFillColor(sf::Color(200,80,80));
    lo.setPosition(lx, ly + 32.f); window_.draw(lo);
    sf::Text hi("120km/h", font_, 11); hi.setFillColor(sf::Color(80,200,80));
    hi.setPosition(lx + steps * 2.f - 55.f, ly + 32.f); window_.draw(hi);

    // Personality legend
    float ly2 = ly + 52.f;
    sf::Text t2("Outline: Personality", font_, 13);
    t2.setFillColor(sf::Color(200, 200, 200));
    t2.setPosition(lx, ly2); window_.draw(t2);
    for (int i = 0; i < steps; ++i) {
        sf::RectangleShape b({ 2.f, 12.f });
        b.setPosition(lx + i * 2.f, ly2 + 18.f);
        b.setFillColor(aggrColor((float)i / steps));
        window_.draw(b);
    }
    sf::Text calm("Calm", font_, 11); calm.setFillColor(sf::Color(80,200,80));
    calm.setPosition(lx, ly2 + 32.f); window_.draw(calm);
    sf::Text aggr("Aggr", font_, 11); aggr.setFillColor(sf::Color(255,60,30));
    aggr.setPosition(lx + steps * 2.f - 30.f, ly2 + 32.f); window_.draw(aggr);
}
