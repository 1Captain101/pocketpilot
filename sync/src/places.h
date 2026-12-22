#pragma once
// Build /map/places/*.dat + .idx from an Overpass JSON file saved on SD.
#include <stdint.h>
#include <Arduino.h>

bool buildPlacesFromOverpass(const char *jsonPath, const char *outDatPath, const char *outIdxPath,
                             uint32_t &outPlaces, uint32_t &outKeys);
