#include "io/scan_log.hpp"

#include <bit>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <stdexcept>

namespace slam {
namespace {

static_assert(std::endian::native == std::endian::little);

constexpr char kMagic[9] = "SCANLOG1";
constexpr double kUnit = 0.002;

template <typename T>
T take(const std::vector<std::uint8_t>& bytes, std::size_t& at) {
  if (bytes.size() - at < sizeof(T)) throw std::runtime_error("scan log ends in the middle");
  T value;
  std::memcpy(&value, &bytes[at], sizeof(T));
  at += sizeof(T);
  return value;
}

template <typename T>
void put(std::vector<std::uint8_t>& bytes, T value) {
  const auto* p = reinterpret_cast<const std::uint8_t*>(&value);
  bytes.insert(bytes.end(), p, p + sizeof(T));
}

}  // namespace

std::vector<RecordedScan> parseScanLog(const std::vector<std::uint8_t>& bytes) {
  if (bytes.size() < 8 || std::memcmp(bytes.data(), kMagic, 8) != 0)
    throw std::runtime_error("not a scan log");
  std::vector<RecordedScan> out;
  std::size_t at = 8;
  while (at < bytes.size()) {
    RecordedScan record;
    record.scan.time = take<double>(bytes, at);
    record.turn = take<float>(bytes, at);
    const auto count = take<std::uint32_t>(bytes, at);
    if ((bytes.size() - at) / 4 < count) throw std::runtime_error("scan log ends in the middle");
    record.scan.hits.reserve(count);
    for (std::uint32_t k = 0; k < count; ++k) {
      const double x = take<std::int16_t>(bytes, at) * kUnit;
      const double y = take<std::int16_t>(bytes, at) * kUnit;
      record.scan.hits.push_back({x, y});
    }
    out.push_back(std::move(record));
  }
  return out;
}

std::vector<RecordedScan> readScanLog(const std::string& path) {
  std::ifstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error("cannot read " + path);
  const std::vector<std::uint8_t> bytes{std::istreambuf_iterator<char>(file), {}};
  return parseScanLog(bytes);
}

std::vector<std::uint8_t> formatScanLog(const std::vector<RecordedScan>& scans) {
  std::vector<std::uint8_t> bytes(kMagic, kMagic + 8);
  for (const RecordedScan& record : scans) {
    put(bytes, record.scan.time);
    put(bytes, static_cast<float>(record.turn));
    put(bytes, static_cast<std::uint32_t>(record.scan.hits.size()));
    for (const Vec2& p : record.scan.hits) {
      put(bytes, static_cast<std::int16_t>(std::lround(p.x / kUnit)));
      put(bytes, static_cast<std::int16_t>(std::lround(p.y / kUnit)));
    }
  }
  return bytes;
}

}  // namespace slam
