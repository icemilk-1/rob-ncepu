#pragma once
// 2-D speckle removal for the projected occupancy grid. Pure C++11, no ROS or
// PCL, so the geometry can be unit-tested offline.
//
// /projected_map is a column projection of the octree: every occupied voxel
// marks the 2-D cell below it. A single stray return (ground-ring residue, a
// transient reflector, map noise) therefore becomes an isolated occupied cell
// that the planner treats as a lethal obstacle. With nav.inflate_m near 0.45 m
// each such cell closes a ~0.9 m disc, so a few cells can block a chair-width
// gap that has nothing physically inside it.
//
// Occupied cells are grouped by 8-connectivity; components of at most
// `max_cells` cells are rewritten to `free_value` (default 0 = known free, so
// allow_unknown=false planners may pass). Larger structures -- chair seats,
// walls, boxes -- are untouched. Chair legs are frequently observed as small
// clusters too, so `max_cells` must stay small (single digits): this is a
// noise filter, not a replacement for obstacle avoidance.
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace lite2_projection {

// Returns the number of occupied cells that were rewritten.
inline std::size_t removeSmallOccupiedComponents(
    std::vector<std::int8_t>& data, unsigned width, unsigned height,
    unsigned max_cells, std::int8_t occupied_value = 100,
    std::int8_t free_value = 0) {
  if (width == 0 || height == 0) {
    if (!data.empty()) throw std::invalid_argument("projected grid size mismatch");
    return 0;
  }
  if (data.size() != static_cast<std::size_t>(width) * height)
    throw std::invalid_argument("projected grid size mismatch");
  if (max_cells == 0) return 0;

  std::vector<std::uint8_t> visited(data.size(), 0);
  std::vector<std::size_t> stack;
  std::vector<std::size_t> component;
  std::size_t removed = 0;
  for (std::size_t start = 0; start < data.size(); ++start) {
    if (visited[start] != 0 || data[start] != occupied_value) continue;
    stack.clear();
    component.clear();
    stack.push_back(start);
    visited[start] = 1;
    while (!stack.empty()) {
      const std::size_t index = stack.back();
      stack.pop_back();
      component.push_back(index);
      const int x = static_cast<int>(index % width);
      const int y = static_cast<int>(index / width);
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dy == 0) continue;
          const int nx = x + dx;
          const int ny = y + dy;
          if (nx < 0 || ny < 0 || nx >= static_cast<int>(width) ||
              ny >= static_cast<int>(height))
            continue;
          const std::size_t neighbor = static_cast<std::size_t>(ny) * width + nx;
          if (visited[neighbor] != 0 || data[neighbor] != occupied_value) continue;
          visited[neighbor] = 1;
          stack.push_back(neighbor);
        }
      }
    }
    if (component.size() <= max_cells) {
      for (std::size_t index : component) data[index] = free_value;
      removed += component.size();
    }
  }
  return removed;
}

}  // namespace lite2_projection
