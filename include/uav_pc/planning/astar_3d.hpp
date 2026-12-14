#pragma once

#include <vector>

#include "uav_pc/mapping/voxel_grid.hpp"

namespace uav_pc {

struct AStarConfig {
  double tie_breaker{1.001};   // 轻微启发加权，加速 3D 搜索
  int max_expansions{60000};   // 算力保护上限，保证实时性
  bool allow_diagonal{true};   // 26 邻域搜索
};

// 3D A* 前端路径搜索 + 视线剪枝 (Line-of-Sight Shortcut)
class AStar3D {
 public:
  explicit AStar3D(const AStarConfig& cfg = AStarConfig{});

  bool Plan(const VoxelGrid& grid, const Vec3& start, const Vec3& goal,
            std::vector<Vec3>& out_path) const;

  // 消除冗余共线/可视中间点，保留稀疏关键航点供 Minimum Snap 使用
  static std::vector<Vec3> SimplifyPath(const VoxelGrid& grid,
                                        const std::vector<Vec3>& raw_path,
                                        double max_seg_length_m = 4.0);

 private:
  AStarConfig cfg_;
};

}  // namespace uav_pc
