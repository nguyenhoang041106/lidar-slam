// A small random number generator that gives the same sequence on every
// platform. The standard library's distributions do not promise that, and the
// native and WebAssembly builds have to agree.
#pragma once

#include <cmath>
#include <cstdint>

namespace slam {

class Rng {
 public:
  explicit Rng(std::uint64_t seed = 1) {
    // SplitMix64 spreads a small seed over the whole state.
    for (auto& word : state_) {
      seed += 0x9e3779b97f4a7c15ULL;
      std::uint64_t z = seed;
      z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
      z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
      word = z ^ (z >> 31);
    }
  }

  // xoshiro256++ (Blackman and Vigna).
  std::uint64_t next() {
    const std::uint64_t result = rotl(state_[0] + state_[3], 23) + state_[0];
    const std::uint64_t t = state_[1] << 17;
    state_[2] ^= state_[0];
    state_[3] ^= state_[1];
    state_[1] ^= state_[2];
    state_[0] ^= state_[3];
    state_[2] ^= t;
    state_[3] = rotl(state_[3], 45);
    return result;
  }

  // Uniform in [0, 1).
  double uniform() { return static_cast<double>(next() >> 11) * 0x1.0p-53; }
  double uniform(double lo, double hi) { return lo + (hi - lo) * uniform(); }

  // Normal distribution, Box-Muller.
  double gaussian(double sigma = 1.0) {
    if (hasSpare_) {
      hasSpare_ = false;
      return spare_ * sigma;
    }
    const double u = 1.0 - uniform();
    const double v = 2.0 * 3.14159265358979323846 * uniform();
    const double r = std::sqrt(-2.0 * std::log(u));
    spare_ = r * std::sin(v);
    hasSpare_ = true;
    return r * std::cos(v) * sigma;
  }

 private:
  static std::uint64_t rotl(std::uint64_t x, int k) { return (x << k) | (x >> (64 - k)); }

  std::uint64_t state_[4];
  double spare_ = 0.0;
  bool hasSpare_ = false;
};

}  // namespace slam
