#pragma once
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#define REQUIRE(condition) do { if (!(condition)) throw std::runtime_error( \
  std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " #condition); } while (false)

namespace test_support {
using Case = std::pair<std::string, std::function<void()>>;
inline int run(int argc, char** argv, const std::vector<Case>& cases) {
  std::string selected;
  if (argc == 2 && std::string(argv[1]) == "--self-test-failure") {
    try { REQUIRE(false); }
    catch (const std::exception&) { return 1; }
    return 0;
  }
  if (argc == 3 && std::string(argv[1]) == "--case") selected = argv[2];
  else if (argc != 1) { std::cerr << "Usage: [--case NAME]\n"; return 2; }
  int count = 0, failures = 0;
  for (const auto& test : cases) {
    if (!selected.empty() && selected != test.first) continue;
    ++count;
    try {
      test.second();
      std::cout << "{\"id\":\"" << test.first << "\",\"status\":\"PASS\"}\n";
    } catch (const std::exception& error) {
      ++failures;
      std::cerr << test.first << ": " << error.what() << '\n';
      std::cout << "{\"id\":\"" << test.first << "\",\"status\":\"FAIL\"}\n";
    }
  }
  if (!count) { std::cerr << "No matching test case\n"; return 2; }
  return failures ? 1 : 0;
}
} // namespace test_support
