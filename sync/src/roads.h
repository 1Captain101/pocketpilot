#pragma once
// Build a O-NAV RD01 road file from an Overpass "out geom" JSON file on SD.
#include <stdint.h>
#include <Arduino.h>

// loOnly = false: keep every highway way in the JSON (detailed roads).
// loOnly = true : keep only motorway/trunk/primary/secondary (major roads).
// stepM: point spacing in metres (<= 0 uses 35 m for detailed, 100 m for main).
bool buildRoadFileFromOverpass(const char *jsonPath, bool loOnly, const char *outPath, uint32_t &outNodes,
                               uint32_t &outEdges, double stepM = 0.0);
