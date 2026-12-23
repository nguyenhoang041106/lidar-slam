#include <cstring>

#include "check.hpp"

// Runs all tests, or those whose name contains the first argument.
int main(int argc, char** argv) {
  int run = 0, failed = 0;
  for (const auto& c : check::cases()) {
    if (argc > 1 && c.name.find(argv[1]) == std::string::npos) continue;
    const int before = check::failures();
    c.body();
    ++run;
    const bool ok = check::failures() == before;
    failed += !ok;
    std::cout << (ok ? "ok    " : "FAIL  ") << c.name << '\n';
  }
  std::cout << run - failed << " of " << run << " tests passed\n";
  return failed == 0 && run > 0 ? 0 : 1;
}
