#include <cstdio>

#include "check.hpp"

// Runs all tests, or those whose name contains the argument. An argument like 2/4
// runs every fourth test, beginning with the second, to share them between processes.
int main(int argc, char** argv) {
  int part = 1, parts = 1;
  const char* filter = argc > 1 ? argv[1] : "";
  if (std::sscanf(filter, "%d/%d", &part, &parts) == 2 && parts > 0) filter = "";
  int run = 0, failed = 0, index = 0;
  for (const auto& c : check::cases()) {
    if (c.name.find(filter) == std::string::npos) continue;
    if (index++ % parts != part - 1) continue;
    const int before = check::failures();
    c.body();
    ++run;
    const bool ok = check::failures() == before;
    failed += !ok;
    std::cout << (ok ? "ok    " : "FAIL  ") << c.name << std::endl;
  }
  std::cout << run - failed << " of " << run << " tests passed\n";
  return failed == 0 && run > 0 ? 0 : 1;
}
