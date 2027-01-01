#include "io/image.hpp"

#include <algorithm>
#include <array>
#include <fstream>
#include <string>
#include <stdexcept>

namespace slam {
namespace {

std::uint32_t crc32(const std::uint8_t* data, std::size_t size) {
  static const auto table = [] {
    std::array<std::uint32_t, 256> t{};
    for (std::uint32_t n = 0; n < 256; ++n) {
      std::uint32_t c = n;
      for (int k = 0; k < 8; ++k) c = c & 1 ? 0xedb88320u ^ (c >> 1) : c >> 1;
      t[n] = c;
    }
    return t;
  }();
  std::uint32_t c = 0xffffffffu;
  for (std::size_t k = 0; k < size; ++k) c = table[(c ^ data[k]) & 0xff] ^ (c >> 8);
  return c ^ 0xffffffffu;
}

void put32(std::vector<std::uint8_t>& out, std::uint32_t v) {
  for (int shift : {24, 16, 8, 0}) out.push_back(static_cast<std::uint8_t>(v >> shift));
}

void write32(std::ofstream& file, std::uint32_t v) {
  for (int shift : {24, 16, 8, 0}) file.put(static_cast<char>(v >> shift));
}

void putChunk(std::ofstream& file, const char* type, const std::vector<std::uint8_t>& data) {
  std::string chunk(type, 4);
  chunk.append(data.begin(), data.end());
  write32(file, static_cast<std::uint32_t>(data.size()));
  file.write(chunk.data(), static_cast<std::streamsize>(chunk.size()));
  write32(file, crc32(reinterpret_cast<const std::uint8_t*>(chunk.data()), chunk.size()));
}

}  // namespace

Image::Image(int width, int height, Color fill)
    : width_(width), height_(height), pixels_(static_cast<std::size_t>(width) * height * 3) {
  for (std::size_t k = 0; k < pixels_.size(); k += 3) {
    pixels_[k] = fill.r;
    pixels_[k + 1] = fill.g;
    pixels_[k + 2] = fill.b;
  }
}

Image Image::fromGrid(const OccupancyGrid& grid) {
  Image image(std::max(1, grid.width()), std::max(1, grid.height()), {205, 208, 212});
  image.resolution_ = grid.resolution();
  image.minX_ = grid.minX();
  image.minY_ = grid.minY();
  for (int y = 0; y < grid.height(); ++y)
    for (int x = 0; x < grid.width(); ++x) {
      const auto raw = grid.cells()[static_cast<std::size_t>(y) * grid.width() + x];
      if (raw == 0) continue;
      const double p = OccupancyGrid::kProbability[raw];
      const auto shade = static_cast<std::uint8_t>(255.0 * std::clamp(1.25 - 1.3 * p, 0.05, 1.0));
      image.set(x, grid.height() - 1 - y, {shade, shade, shade});
    }
  return image;
}

void Image::set(int x, int y, Color color) {
  if (x < 0 || y < 0 || x >= width_ || y >= height_) return;
  const std::size_t k = (static_cast<std::size_t>(y) * width_ + x) * 3;
  pixels_[k] = color.r;
  pixels_[k + 1] = color.g;
  pixels_[k + 2] = color.b;
}

void Image::trace(const std::vector<Pose2>& poses, Color color) {
  for (std::size_t k = 1; k < poses.size(); ++k) {
    const Vec2 a = poses[k - 1].translation(), b = poses[k].translation();
    const int steps = 1 + static_cast<int>((b - a).norm() / resolution_ * 2.0);
    for (int s = 0; s <= steps; ++s) {
      const Vec2 p = a + (b - a) * (static_cast<double>(s) / steps);
      const int x = static_cast<int>(std::floor(p.x / resolution_)) - minX_;
      const int y = height_ - 1 - (static_cast<int>(std::floor(p.y / resolution_)) - minY_);
      for (int dy = 0; dy < 2; ++dy)
        for (int dx = 0; dx < 2; ++dx) set(x + dx, y + dy, color);
    }
  }
}

void Image::writePng(const std::string& path) const {
  std::ofstream file(path, std::ios::binary);
  if (!file) throw std::runtime_error("cannot write " + path);
  const std::uint8_t signature[8] = {0x89, 'P', 'N', 'G', '\r', '\n', 0x1a, '\n'};
  file.write(reinterpret_cast<const char*>(signature), 8);

  std::vector<std::uint8_t> header;
  put32(header, static_cast<std::uint32_t>(width_));
  put32(header, static_cast<std::uint32_t>(height_));
  for (std::uint8_t v : {8, 2, 0, 0, 0}) header.push_back(v);
  putChunk(file, "IHDR", header);

  // Rows with a zero filter byte, kept in uncompressed deflate blocks.
  std::vector<std::uint8_t> raw;
  raw.reserve(pixels_.size() + height_);
  for (int y = 0; y < height_; ++y) {
    raw.push_back(0);
    const auto* row = &pixels_[static_cast<std::size_t>(y) * width_ * 3];
    raw.insert(raw.end(), row, row + static_cast<std::size_t>(width_) * 3);
  }
  std::vector<std::uint8_t> data{0x78, 0x01};
  std::uint32_t a = 1, b = 0;
  for (std::size_t at = 0; at < raw.size();) {
    const std::size_t size = std::min<std::size_t>(65535, raw.size() - at);
    data.push_back(at + size == raw.size());
    data.push_back(static_cast<std::uint8_t>(size));
    data.push_back(static_cast<std::uint8_t>(size >> 8));
    data.push_back(static_cast<std::uint8_t>(~size));
    data.push_back(static_cast<std::uint8_t>(~size >> 8));
    for (std::size_t k = 0; k < size; ++k) {
      data.push_back(raw[at + k]);
      a = (a + raw[at + k]) % 65521;
      b = (b + a) % 65521;
    }
    at += size;
  }
  put32(data, (b << 16) | a);
  putChunk(file, "IDAT", data);
  putChunk(file, "IEND", {});
  if (!file.flush()) throw std::runtime_error("cannot write " + path);
}

}  // namespace slam
