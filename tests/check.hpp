// A minimal test harness: TEST(name) { CHECK(...); CHECK_NEAR(a, b, tolerance); }
#pragma once

#include <cmath>
#include <functional>
#include <iostream>
#include <string>
#include <vector>

namespace check {

struct Case {
  std::string name;
  std::function<void()> body;
};

inline std::vector<Case>& cases() {
  static std::vector<Case> all;
  return all;
}
inline int& failures() {
  static int count = 0;
  return count;
}
struct Register {
  Register(const char* name, std::function<void()> body) { cases().push_back({name, body}); }
};
inline void report(bool ok, const char* file, int line, const std::string& what) {
  if (ok) return;
  ++failures();
  std::cerr << "  " << file << ':' << line << ": " << what << '\n';
}

}  // namespace check

#define TEST(name)                                          \
  static void name();                                       \
  static const check::Register register_##name(#name, name); \
  static void name()

#define CHECK(condition) check::report((condition), __FILE__, __LINE__, #condition)

#define CHECK_NEAR(a, b, tolerance)                                                         \
  do {                                                                                      \
    const double va = (a), vb = (b);                                                        \
    check::report(std::abs(va - vb) <= (tolerance), __FILE__, __LINE__,                     \
                  std::string(#a " = ") + std::to_string(va) + ", expected " +              \
                      std::to_string(vb) + " +/- " + std::to_string(double(tolerance)));    \
  } while (false)
