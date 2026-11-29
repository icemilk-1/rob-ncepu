// Offline test for the projected-grid speckle filter.
// Build (from the package root):
//   g++ -std=c++11 -O2 -Iinclude test/projected_speckle_test.cpp -o projected_speckle_test
#include "octomap_server/projected_speckle.hpp"
#include <cassert>
#include <cstdint>
#include <iostream>
#include <stdexcept>
#include <vector>

namespace {

using lite2_projection::removeSmallOccupiedComponents;

constexpr std::int8_t kFree = 0;
constexpr std::int8_t kUnknown = -1;
constexpr std::int8_t kOccupied = 100;

std::vector<std::int8_t> blank(unsigned width, unsigned height) {
  return std::vector<std::int8_t>(static_cast<std::size_t>(width) * height, kUnknown);
}

void set(std::vector<std::int8_t>& grid, unsigned width, unsigned x, unsigned y,
         std::int8_t value = kOccupied) {
  grid[static_cast<std::size_t>(y) * width + x] = value;
}

}  // namespace

int main() {
  // A lone occupied cell is removed and becomes known free.
  {
    auto grid = blank(10, 10);
    set(grid, 10, 4, 4);
    const std::size_t removed = removeSmallOccupiedComponents(grid, 10, 10, 3);
    assert(removed == 1);
    assert(grid[4 * 10 + 4] == kFree);
  }

  // Two adjacent cells form one component of size 2.
  {
    auto grid = blank(10, 10);
    set(grid, 10, 2, 2);
    set(grid, 10, 3, 2);
    assert(removeSmallOccupiedComponents(grid, 10, 10, 3) == 2);
    assert(grid[2 * 10 + 2] == kFree && grid[2 * 10 + 3] == kFree);
  }

  // 8-connectivity: a diagonal pair counts as one component.
  {
    auto grid = blank(10, 10);
    set(grid, 10, 5, 5);
    set(grid, 10, 6, 6);
    assert(removeSmallOccupiedComponents(grid, 10, 10, 1) == 0);
    assert(grid[5 * 10 + 5] == kOccupied);
    auto second = blank(10, 10);
    set(second, 10, 5, 5);
    set(second, 10, 6, 6);
    assert(removeSmallOccupiedComponents(second, 10, 10, 2) == 2);
  }

  // A 2x2 block is a component of size 4: kept when the limit is 3.
  {
    auto grid = blank(10, 10);
    for (unsigned y = 3; y < 5; ++y)
      for (unsigned x = 3; x < 5; ++x) set(grid, 10, x, y);
    assert(removeSmallOccupiedComponents(grid, 10, 10, 3) == 0);
    for (unsigned y = 3; y < 5; ++y)
      for (unsigned x = 3; x < 5; ++x) assert(grid[y * 10 + x] == kOccupied);
  }

  // Real structure stays: a wall row and a 5-cell ring fragment.
  {
    auto grid = blank(20, 20);
    for (unsigned x = 0; x < 20; ++x) set(grid, 20, x, 10);
    for (unsigned x = 3; x < 8; ++x) set(grid, 20, x, 4);
    assert(removeSmallOccupiedComponents(grid, 20, 20, 4) == 0);
    assert(grid[10 * 20 + 0] == kOccupied && grid[4 * 20 + 7] == kOccupied);
  }

  // Two separate speckles are both removed.
  {
    auto grid = blank(10, 10);
    set(grid, 10, 1, 1);
    set(grid, 10, 8, 8);
    assert(removeSmallOccupiedComponents(grid, 10, 10, 4) == 2);
  }

  // Free and unknown values are never rewritten.
  {
    auto grid = blank(10, 10);
    set(grid, 10, 0, 0, kFree);
    set(grid, 10, 9, 9, kUnknown);
    assert(removeSmallOccupiedComponents(grid, 10, 10, 4) == 0);
    assert(grid[0] == kFree && grid[99] == kUnknown);
  }

  // Limits: 0 disables; a size mismatch is a programming error.
  {
    auto grid = blank(5, 5);
    set(grid, 5, 2, 2);
    assert(removeSmallOccupiedComponents(grid, 5, 5, 0) == 0);
    assert(grid[2 * 5 + 2] == kOccupied);
    bool threw = false;
    try {
      removeSmallOccupiedComponents(grid, 6, 5, 4);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    assert(threw);
  }

  // A component straddling the grid border is still measured by its visible
  // cells only; a large one remains.
  {
    auto grid = blank(6, 6);
    for (unsigned y = 0; y < 3; ++y)
      for (unsigned x = 0; x < 3; ++x) set(grid, 6, x, y);
    assert(removeSmallOccupiedComponents(grid, 6, 6, 4) == 0);
  }

  std::cout << "PROJECTED_SPECKLE_TESTS_PASSED\n";
  return 0;
}
