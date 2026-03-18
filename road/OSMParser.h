#pragma once
#include "RoadNetwork.h"
#include <string>

struct OSMParserOptions {
    std::string nameFilter;
    float       pixelsPerMeter  = 3.0f;
    bool        includePrimary  = false;
    bool        includeTrunk    = true;
    bool        includeMotorway = true;
};

class OSMParser {
public:
    static bool parse(const std::string& filepath,
                      RoadNetwork& network,
                      const OSMParserOptions& opts = OSMParserOptions{});
};
