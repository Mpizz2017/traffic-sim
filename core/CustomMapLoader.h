#pragma once
#include "../road/RoadNetwork.h"
#include <string>
#include <fstream>
#include <iostream>

// Simple JSON value extractor (no external dependency)
// Only handles the flat structure produced by osm_to_json.py / road_editor.html
namespace JsonUtil {
    inline double getDouble(const std::string& json, const std::string& key, double def = 0.0) {
        auto pos = json.find("\"" + key + "\"");
        if (pos == std::string::npos) return def;
        auto colon = json.find(':', pos);
        if (colon == std::string::npos) return def;
        try { return std::stod(json.substr(colon + 1)); } catch (...) { return def; }
    }
    inline int getInt(const std::string& json, const std::string& key, int def = 0) {
        return static_cast<int>(getDouble(json, key, def));
    }
    inline std::string getString(const std::string& json, const std::string& key, const std::string& def = "") {
        auto pos = json.find("\"" + key + "\"");
        if (pos == std::string::npos) return def;
        auto q1 = json.find('"', json.find(':', pos) + 1);
        if (q1 == std::string::npos) return def;
        auto q2 = json.find('"', q1 + 1);
        if (q2 == std::string::npos) return def;
        return json.substr(q1 + 1, q2 - q1 - 1);
    }
}

// ------------------------------------------------------------
// CustomMapLoader
// Reads roads.json produced by osm_to_json.py or road_editor.html
// and populates a RoadNetwork.
// ------------------------------------------------------------
class CustomMapLoader {
public:
    static bool load(const std::string& filepath, RoadNetwork& network) {
        std::ifstream f(filepath);
        if (!f) {
            std::cerr << "[CustomMapLoader] Cannot open: " << filepath << "\n";
            return false;
        }
        std::string json((std::istreambuf_iterator<char>(f)),
                          std::istreambuf_iterator<char>());

        // Extract reference point from meta block
        auto metaPos = json.find("\"meta\"");
        double refLat = 0, refLng = 0;
        if (metaPos != std::string::npos) {
            auto metaEnd = json.find('}', metaPos);
            std::string meta = json.substr(metaPos, metaEnd - metaPos);
            refLat = JsonUtil::getDouble(meta, "refLat");
            refLng = JsonUtil::getDouble(meta, "refLng");
        }

        std::cout << "[CustomMapLoader] Ref: (" << refLat << ", " << refLng << ")\n";

        // Parse segments array
        int roadsAdded = 0;
        auto segPos = json.find("\"segments\"");
        if (segPos == std::string::npos) {
            std::cerr << "[CustomMapLoader] No segments array found\n";
            return false;
        }

        // Walk through each { } object in the segments array
        size_t pos = json.find('[', segPos);
        int depth  = 0;
        size_t segStart = std::string::npos;

        while (pos < json.size()) {
            char c = json[pos];
            if (c == '{') {
                if (depth == 0) segStart = pos;
                ++depth;
            } else if (c == '}') {
                --depth;
                if (depth == 0 && segStart != std::string::npos) {
                    std::string seg = json.substr(segStart, pos - segStart + 1);
                    addSegment(seg, network, refLat, refLng);
                    ++roadsAdded;
                    segStart = std::string::npos;
                }
            } else if (c == ']' && depth == 0) {
                break;
            }
            ++pos;
        }

        std::cout << "[CustomMapLoader] Loaded " << roadsAdded << " segments\n";
        network.buildGraph();
        return roadsAdded > 0;
    }

private:
    static void addSegment(const std::string& seg,
                           RoadNetwork& network,
                           double refLat, double refLng)
    {
        std::string type  = JsonUtil::getString(seg, "type", "highway");
        int         lanes = JsonUtil::getInt(seg, "lanes", 2);
        std::string name  = JsonUtil::getString(seg, "name", "");
        lanes = std::clamp(lanes, 1, 6);

        bool isRamp = (type == "onramp" || type == "offramp" || type == "merge");

        // Extract points array
        std::vector<sf::Vector2f> points;
        std::vector<long long>    allRefs;

        double mPerDegLat = 111320.0;
        double mPerDegLng = 111320.0 * std::cos(refLat * M_PI / 180.0);

        size_t ptsPos = seg.find("\"points\"");
        if (ptsPos != std::string::npos) {
            size_t arrStart = seg.find('[', ptsPos);
            int ptDepth = 0;
            size_t ptStart = std::string::npos;
            size_t p = arrStart;
            long long fakeId = 1;

            while (p < seg.size()) {
                char c = seg[p];
                if (c == '{') {
                    if (ptDepth == 0) ptStart = p;
                    ++ptDepth;
                } else if (c == '}') {
                    --ptDepth;
                    if (ptDepth == 0 && ptStart != std::string::npos) {
                        std::string pt = seg.substr(ptStart, p - ptStart + 1);

                        // Try mx/my first (already in metres), fall back to lat/lng
                        float mx, my;
                        auto mxPos = pt.find("\"mx\"");
                        if (mxPos != std::string::npos) {
                            mx = static_cast<float>(JsonUtil::getDouble(pt, "mx"));
                            my = static_cast<float>(JsonUtil::getDouble(pt, "my"));
                        } else {
                            double lat = JsonUtil::getDouble(pt, "lat");
                            double lng = JsonUtil::getDouble(pt, "lng");
                            mx = static_cast<float>((lng - refLng) * mPerDegLng);
                            my = static_cast<float>(-(lat - refLat) * mPerDegLat);
                        }

                        points.push_back({ mx, my });
                        allRefs.push_back(fakeId++);  // synthetic IDs
                        ptStart = std::string::npos;
                    }
                } else if (c == ']' && ptDepth == 0) {
                    break;
                }
                ++p;
            }
        }

        if (points.size() < 2) return;

        // Use point index as synthetic node ID for junction graph
        // (real topology from connects_to is handled by buildGraph via shared coords)
        long long startNode = allRefs.front();
        long long endNode   = allRefs.back();

        network.addRoad(std::move(points), lanes, name,
                        startNode, endNode, isRamp, true, std::move(allRefs));
    }
};
