#include "OSMParser.h"
#include <pugixml.hpp>
#include <unordered_map>
#include <iostream>
#include <cmath>
#include <algorithm>

struct Projection {
    double refLat, refLon;
    // Always outputs metres — renderer handles pixel conversion
    sf::Vector2f project(double lat, double lon) const {
        const double mPerDegLat = 111320.0;
        const double mPerDegLon = 111320.0 * std::cos(refLat * M_PI / 180.0);
        float x = static_cast<float>((lon - refLon) * mPerDegLon);
        float y = static_cast<float>(-(lat - refLat) * mPerDegLat);
        return { x, y };
    }
};

bool OSMParser::parse(const std::string& filepath,
                      RoadNetwork& network,
                      const OSMParserOptions& opts)
{
    pugi::xml_document doc;
    pugi::xml_parse_result result = doc.load_file(filepath.c_str());
    if (!result) {
        std::cerr << "[OSMParser] Failed: " << result.description() << "\n";
        return false;
    }
    pugi::xml_node root = doc.child("osm");
    if (!root) { std::cerr << "[OSMParser] No <osm> root.\n"; return false; }

    std::unordered_map<long long, std::pair<double,double>> nodeMap;
    double minLat=90, maxLat=-90, minLon=180, maxLon=-180;
    for (auto node : root.children("node")) {
        long long id = node.attribute("id").as_llong();
        double lat   = node.attribute("lat").as_double();
        double lon   = node.attribute("lon").as_double();
        nodeMap[id]  = { lat, lon };
        minLat = std::min(minLat, lat); maxLat = std::max(maxLat, lat);
        minLon = std::min(minLon, lon); maxLon = std::max(maxLon, lon);
    }
    if (nodeMap.empty()) { std::cerr << "[OSMParser] No nodes.\n"; return false; }

    Projection proj {
        (minLat + maxLat) / 2.0,
        (minLon + maxLon) / 2.0
    };
    std::cout << "[OSMParser] " << nodeMap.size() << " nodes\n";

    int roadsAdded = 0, rampsAdded = 0;
    for (auto way : root.children("way")) {
        std::string highway, name, lanesStr, onewayStr;
        for (auto tag : way.children("tag")) {
            std::string k = tag.attribute("k").as_string();
            std::string v = tag.attribute("v").as_string();
            if (k == "highway") highway   = v;
            if (k == "name")    name      = v;
            if (k == "lanes")   lanesStr  = v;
            if (k == "oneway")  onewayStr = v;
        }

        bool isMainRoad =
            (opts.includeMotorway && highway == "motorway") ||
            (opts.includeTrunk    && highway == "trunk")    ||
            (opts.includePrimary  && highway == "primary");

        bool isRamp =
            (opts.includeMotorway && highway == "motorway_link") ||
            (opts.includeTrunk    && highway == "trunk_link")    ||
            (opts.includePrimary  && highway == "primary_link");

        if (!isMainRoad && !isRamp) continue;

        // Name filter only on main roads — ramps are unnamed
        if (isMainRoad && !opts.nameFilter.empty() &&
            name.find(opts.nameFilter) == std::string::npos) continue;

        std::vector<long long> refs;
        for (auto nd : way.children("nd"))
            refs.push_back(nd.attribute("ref").as_llong());
        if (refs.size() < 2) continue;

        std::vector<sf::Vector2f> points;
        for (long long ref : refs) {
            auto it = nodeMap.find(ref);
            if (it != nodeMap.end())
                points.push_back(proj.project(it->second.first, it->second.second));
        }
        if (points.size() < 2) continue;

        int numLanes = isRamp ? 1 : 2;
        if (!lanesStr.empty()) {
            try { numLanes = std::stoi(lanesStr); } catch (...) {}
        }
        numLanes = std::clamp(numLanes, 1, 6);

        bool oneway = (onewayStr == "yes" || onewayStr == "1" || onewayStr == "true");

        network.addRoad(std::move(points), numLanes, name,
                        refs.front(), refs.back(), isRamp, oneway,
                        refs);  // pass all node IDs for classification

        if (isRamp) ++rampsAdded;
        else        ++roadsAdded;
    }

    std::cout << "[OSMParser] Added " << roadsAdded
              << " road segments, " << rampsAdded << " ramps\n";
    network.buildGraph();
    return roadsAdded > 0;
}
