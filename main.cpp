#include "vehicle/Car.h"
#include "vehicle/Truck.h"
#include "road/RoadNetwork.h"
#include "road/OSMParser.h"
#include "road/StraightHighway.h"
#include "render/Renderer.h"
#include "render/Camera.h"
#include "core/SimConfig.h"
#include "core/TrafficManager.h"
#include "core/CustomMapLoader.h"

#include <SFML/Graphics.hpp>
#include <memory>
#include <iostream>
#include <filesystem>
#include <string>

// ------------------------------------------------------------
// Shared vehicle spawner for OSM roads
// ------------------------------------------------------------
static void spawnOSMVehicles(RoadNetwork& network, const DensityConfig& density) {
    int seed = 0, spawned = 0, skipped = 0;

    for (auto& road : network.roads()) {
        float len    = road->totalLength();
        bool  isRamp = road->isRamp;

        if (len < MIN_ROAD_LENGTH) { ++skipped; continue; }

        // Skip off-ramps — they fill naturally as vehicles exit
        if (road->rampType == Road::RampType::OFFRAMP) continue;

        // On-ramps get fewer vehicles and slower speed
        int   perLane = isRamp
            ? std::min(2, static_cast<int>(len / MIN_SPAWN_GAP) - 1)
            : std::min(density.vehiclesPerLane,
                       static_cast<int>(len / MIN_SPAWN_GAP) - 1);
        float spd = isRamp ? density.spawnSpeed * 0.6f : density.spawnSpeed;

        // On-ramps only use rightmost lane
        int laneStart = isRamp ? road->numLanes() - 1 : 0;

        for (int li = laneStart; li < road->numLanes(); ++li) {
            if (perLane <= 0) continue;
            float spacing = len / (perLane + 1);
            float laneOff = li * (spacing / road->numLanes());

            for (int i = 0; i < perLane; ++i) {
                float pos = spacing * (i + 1) + laneOff;
                pos = std::min(pos, len - 10.f);

                auto p   = Personality::random(seed);
                auto car = std::make_unique<Car>(pos, spd + (seed % 5) - 2.f, p);

                // Assign random exit to highway vehicles
                if (!isRamp) {
                    long long exitNode = network.assignRandomExit(0.15f);
                    if (exitNode) car->assignExit(exitNode);
                }

                road->lane(li).addVehicle(std::move(car));
                ++seed; ++spawned;
            }
        }
    }
    std::cout << "[Main] Density: " << density.label
              << " | Spawned " << spawned << " vehicles ("
              << skipped << " short segments skipped)\n";
}

// ------------------------------------------------------------
// Shared render loop
// ------------------------------------------------------------
static void runLoop(sf::RenderWindow& window, RoadNetwork& network,
                    sf::Vector2f startCenter)
{
    Camera         camera(WINDOW_W, WINDOW_H);
    Renderer       renderer(window);
    TrafficManager traffic(network);
    camera.view().setCenter(startCenter);

    float simTime = 0.f, accum = 0.f;
    bool  paused  = false;
    sf::Clock clock;

    std::cout << "[Main] Running\n"
              << "  Space=pause  WASD=pan  Scroll=zoom  Middle=drag\n";

    while (window.isOpen()) {
        float dt = std::min(clock.restart().asSeconds(), 0.05f);
        sf::Event ev;
        while (window.pollEvent(ev)) {
            if (ev.type == sf::Event::Closed) window.close();

            if (ev.type == sf::Event::KeyPressed) {
                if (ev.key.code == sf::Keyboard::Space) paused = !paused;
            }

            camera.handleEvent(ev);
            if (ev.type == sf::Event::MouseButtonPressed &&
                ev.mouseButton.button == sf::Mouse::Left)
                renderer.handleClick(network, { ev.mouseButton.x, ev.mouseButton.y }, window, camera);
            if (ev.type == sf::Event::MouseButtonPressed &&
                ev.mouseButton.button == sf::Mouse::Right)
                renderer.clearSelection();
        }

        camera.handleRealtimeInput(dt);

        // Smoothly follow selected vehicle — snap if it jumped segments
        sf::Vector2f targetPos = renderer.getSelectedWorldPos(network);
        if (targetPos.x < 1e8f) {
            sf::Vector2f current = camera.view().getCenter();
            float dist = std::sqrt(std::pow(targetPos.x - current.x, 2.f)
                                 + std::pow(targetPos.y - current.y, 2.f));
            if (dist > 200.f) {
                // Segment jump — snap immediately
                camera.view().setCenter(targetPos);
            } else {
                sf::Vector2f next = current + (targetPos - current) * std::min(dt * 5.f, 1.f);
                camera.view().setCenter(next);
            }
        }

        if (!paused) {
            accum += dt;
            while (accum >= SIM_STEP) {
                network.step(SIM_STEP);
                simTime += SIM_STEP;
                accum   -= SIM_STEP;
            }
        }
        window.clear(sf::Color(22, 22, 28));
        renderer.draw(network, simTime, paused, camera, traffic);
        window.display();
    }
}

// ------------------------------------------------------------
// Mode: straight highway
// ------------------------------------------------------------
static void runStraight(sf::RenderWindow& window, const DensityConfig& density) {
    std::cout << "[Main] Mode: Straight Highway ("
              << (StraightHighway::LENGTH_METRES / 1609.f) << " miles, "
              << StraightHighway::NUM_LANES << " lanes)\n";

    RoadNetwork network;
    StraightHighway::build(network);
    StraightHighway::spawnVehicles(network, density);

    // Start camera at the left end, road runs left→right
    runLoop(window, network, { 800.f, 0.f });
}

// ------------------------------------------------------------
// Mode: Merritt Parkway (OSM)
// ------------------------------------------------------------
static void runMerritt(sf::RenderWindow& window, const std::string& osmFile, const DensityConfig& density) {
    std::cout << "[Main] Mode: Merritt Parkway — " << osmFile << "\n";

    RoadNetwork network;
    OSMParserOptions opts;
    opts.nameFilter     = "Merritt";
    opts.pixelsPerMeter = PIXELS_PER_METRE;
    

    if (!OSMParser::parse(osmFile, network, opts) || network.empty()) {
        std::cerr << "[Main] OSM load failed.\n";
        return;
    }

    std::cout << "[Main] Loaded " << network.roadCount() << " segments\n";
    spawnOSMVehicles(network, density);

    const auto& pts = network.roads().front()->points();
    // pts are in metres; convert to pixels for camera
    sf::Vector2f centerM = pts.empty() ? sf::Vector2f{0,0} : pts[pts.size() / 2];
    sf::Vector2f center = { centerM.x * PIXELS_PER_METRE, centerM.y * PIXELS_PER_METRE };
    runLoop(window, network, center);
}

static void runCustom(sf::RenderWindow& window,
                      const std::string& jsonFile,
                      const DensityConfig& density) {
    std::cout << "[Main] Mode: Custom map — " << jsonFile << "\n";

    RoadNetwork network;
    if (!CustomMapLoader::load(jsonFile, network) || network.empty()) {
        std::cerr << "[Main] Failed to load custom map.\n";
        return;
    }

    std::cout << "[Main] Loaded " << network.roadCount() << " segments\n";
    spawnOSMVehicles(network, density);  // reuse same spawner

    const auto& pts = network.roads().front()->points();
    sf::Vector2f centerM = pts.empty() ? sf::Vector2f{0,0} : pts[pts.size()/2];
    sf::Vector2f center  = { centerM.x * PIXELS_PER_METRE, centerM.y * PIXELS_PER_METRE };
    runLoop(window, network, center);
}

// ------------------------------------------------------------
// ------------------------------------------------------------
static void printUsage(const char* prog) {
    std::cout << "Usage:\n"
              << "  " << prog << " straight [density]                  — 50-mile straight highway\n"
              << "  " << prog << " merritt  [density]                  — Merritt (needs data/map.osm)\n"
              << "  " << prog << " merritt  path/to/file.osm [density] — Merritt with custom OSM\n"
              << "  " << prog << " custom   [density]                  — Custom map (data/roads.json)\n"
              << "  " << prog << " custom   path/to/roads.json [density]\n"
              << "  " << prog << "                                      — auto-detect\n"
              << "\nDensity presets: light  moderate  rush  gridlock  (default: moderate)\n";
}

int main(int argc, char* argv[]) {
    sf::RenderWindow window(
        sf::VideoMode(WINDOW_W, WINDOW_H),
        "Traffic Simulation",
        sf::Style::Default);
    window.setFramerateLimit(60);

    std::string mode;
    std::string osmFile    = "data/map.osm";
    std::string customFile = "data/roads.json";
    std::string densityArg = "moderate";

    if (argc >= 2) mode = argv[1];
    if (argc >= 3) {
        std::string a2 = argv[2];
        if (a2 == "light" || a2 == "moderate" || a2 == "rush" || a2 == "gridlock")
            densityArg = a2;
        else if (mode == "custom") customFile = a2;
        else                       osmFile    = a2;
    }
    if (argc >= 4) densityArg = argv[3];

    DensityConfig density = getDensityConfig(densityArg);

    // Auto-detect if no args
    if (mode.empty()) {
        if      (std::filesystem::exists(customFile)) mode = "custom";
        else if (std::filesystem::exists(osmFile))    mode = "merritt";
        else                                          mode = "straight";
        std::cout << "[Main] Auto-detected mode: " << mode << "\n";
        printUsage(argv[0]);
    }

    std::cout << "[Main] Density preset: " << density.label
              << " (" << density.vehiclesPerLane << " veh/lane)\n";

    if (mode == "straight") {
        runStraight(window, density);
    } else if (mode == "merritt") {
        runMerritt(window, osmFile, density);
    } else if (mode == "custom") {
        runCustom(window, customFile, density);
    } else {
        std::cerr << "[Main] Unknown mode '" << mode << "'\n";
        printUsage(argv[0]);
        return 1;
    }

    return 0;
}
