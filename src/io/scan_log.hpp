// Recorded laser scans.
//
// File layout, little endian: the 8 bytes "SCANLOG1", then for each scan a double
// (time in seconds), a float (turn since the scan before, in radians), a uint32
// (number of points) and that many pairs of int16 (x, y in units of 2 mm).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "core/scan.hpp"

namespace slam {

struct RecordedScan {
  Scan scan;
  double turn = 0.0;
};

// Throws std::runtime_error if the data is not a complete scan log.
std::vector<RecordedScan> parseScanLog(const std::vector<std::uint8_t>& bytes);
std::vector<RecordedScan> readScanLog(const std::string& path);
std::vector<std::uint8_t> formatScanLog(const std::vector<RecordedScan>& scans);

}  // namespace slam
