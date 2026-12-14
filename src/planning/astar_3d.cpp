#include "uav_pc/planning/astar_3d.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <vector>

namespace uav_pc {

AStar3D::AStar3D(const AStarConfig& cfg) : cfg_(cfg) {}

bool AStar3D::Plan(const VoxelGrid& grid, const Vec3& start, const Vec3& goal,
                   std::vector<Vec3>& out_path) const {
  out_path.clear();
  if (!grid.IsInside(start) || !grid.IsInside(goal)) return false;

  const GridIndex s_idx = grid.WorldToGrid(start);
  const GridIndex g_idx = grid.WorldToGrid(goal);
  if (grid.IsOccupied(s_idx) || grid.IsOccupied(g_idx)) return false;

  if (s_idx == g_idx || grid.IsSegmentFree(start, goal)) {
    out_path = {start, goal};
    return true;
  }

  const int nx = grid.nx();
  const int ny = grid.ny();
  const int nz = grid.nz();
  const std::size_t total = static_cast<std::size_t>(nx) * ny * nz;

  auto flat = [&](int x, int y, int z) -> std::size_t {
    return (static_cast<std::size_t>(x) * ny + y) * nz + z;
  };

  auto heuristic = [&](int x, int y, int z) -> double {
    const double dx = static_cast<double>(x - g_idx.x);
    const double dy = static_cast<double>(y - g_idx.y);
    const double dz = static_cast<double>(z - g_idx.z);
    return cfg_.tie_breaker * std::sqrt(dx * dx + dy * dy + dz * dz);
  };

  struct OpenNode {
    double f;
    std::size_t id;
    bool operator>(const OpenNode& o) const { return f > o.f; }
  };

  std::vector<double> g_cost(total, std::numeric_limits<double>::infinity());
  std::vector<int> parent(total, -1);
  std::vector<uint8_t> closed(total, 0);
  std::priority_queue<OpenNode, std::vector<OpenNode>, std::greater<OpenNode>>
      open;

  const std::size_t start_id = flat(s_idx.x, s_idx.y, s_idx.z);
  const std::size_t goal_id = flat(g_idx.x, g_idx.y, g_idx.z);
  g_cost[start_id] = 0.0;
  open.push({heuristic(s_idx.x, s_idx.y, s_idx.z), start_id});

  int expansions = 0;
  bool found = false;

  while (!open.empty() && expansions < cfg_.max_expansions) {
    const OpenNode cur = open.top();
    open.pop();

    if (closed[cur.id]) continue;
    closed[cur.id] = 1;
    ++expansions;

    if (cur.id == goal_id) {
      found = true;
      break;
    }

    const int cz = static_cast<int>(cur.id % nz);
    const std::size_t tmp = cur.id / nz;
    const int cy = static_cast<int>(tmp % ny);
    const int cx = static_cast<int>(tmp / ny);

    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        for (int dz = -1; dz <= 1; ++dz) {
          if (dx == 0 && dy == 0 && dz == 0) continue;
          const int manhattan = std::abs(dx) + std::abs(dy) + std::abs(dz);
          if (!cfg_.allow_diagonal && manhattan > 1) continue;

          const GridIndex nb{cx + dx, cy + dy, cz + dz};
          if (!grid.IsInside(nb) || grid.IsOccupied(nb)) continue;

          const std::size_t nb_id = flat(nb.x, nb.y, nb.z);
          if (closed[nb_id]) continue;

          const double step = std::sqrt(static_cast<double>(dx * dx + dy * dy + dz * dz));
          const double cand_g = g_cost[cur.id] + step;
          if (cand_g < g_cost[nb_id]) {
            g_cost[nb_id] = cand_g;
            parent[nb_id] = static_cast<int>(cur.id);
            open.push({cand_g + heuristic(nb.x, nb.y, nb.z), nb_id});
          }
        }
      }
    }
  }

  if (!found) return false;

  // Backtrack path
  std::vector<Vec3> rev;
  rev.push_back(goal);
  int cur_id = static_cast<int>(goal_id);
  while (parent[cur_id] != -1) {
    cur_id = parent[cur_id];
    if (static_cast<std::size_t>(cur_id) == start_id) break;
    const int z = cur_id % nz;
    const int t = cur_id / nz;
    const int y = t % ny;
    const int x = t / ny;
    rev.push_back(grid.GridToWorld({x, y, z}));
  }
  rev.push_back(start);
  std::reverse(rev.begin(), rev.end());
  out_path = std::move(rev);
  return true;
}

std::vector<Vec3> AStar3D::SimplifyPath(const VoxelGrid& grid,
                                        const std::vector<Vec3>& raw_path,
                                        double max_seg_length_m) {
  if (raw_path.size() <= 2) return raw_path;

  // Greedy line-of-sight pruning
  std::vector<Vec3> pruned;
  pruned.push_back(raw_path.front());
  std::size_t anchor = 0;
  while (anchor + 1 < raw_path.size()) {
    std::size_t next = raw_path.size() - 1;
    while (next > anchor + 1) {
      if (grid.IsSegmentFree(raw_path[anchor], raw_path[next])) {
        break;
      }
      --next;
    }
    pruned.push_back(raw_path[next]);
    anchor = next;
  }

  // Subdivide overly long segments so Minimum Snap stays close to safe corridor
  if (max_seg_length_m <= 0.0) return pruned;

  std::vector<Vec3> refined;
  refined.push_back(pruned.front());
  for (std::size_t i = 0; i + 1 < pruned.size(); ++i) {
    const Vec3 a = pruned[i];
    const Vec3 b = pruned[i + 1];
    const double d = (b - a).Norm();
    const int parts = std::max(1, static_cast<int>(std::ceil(d / max_seg_length_m)));
    for (int k = 1; k <= parts; ++k) {
      const double alpha = static_cast<double>(k) / static_cast<double>(parts);
      refined.push_back(a + (b - a) * alpha);
    }
  }
  return refined;
}

}  // namespace uav_pc
