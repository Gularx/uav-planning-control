#pragma once

#include <cstdint>
#include <vector>

#include "uav_pc/common/types.hpp"

namespace uav_pc {

struct GridIndex {
  int x{0};
  int y{0};
  int z{0};

  bool operator==(const GridIndex& o) const {
    return x == o.x && y == o.y && z == o.z;
  }
};

// 轻量 3D 占据栅格地图 (支持障碍物膨胀、射线无碰撞检测)
// 专为 RMUC 2027 28m x 15m 场地及机载轻量算力设计
class VoxelGrid {
 public:
  VoxelGrid(const Vec3& min_bound, const Vec3& max_bound, double resolution_m);

  void Clear();
  void AddBoxObstacle(const BoxObstacle& box, double inflation_m = 0.0);

  bool IsInside(const Vec3& pt) const;
  bool IsInside(const GridIndex& idx) const;
  bool IsOccupied(const Vec3& pt) const;
  bool IsOccupied(const GridIndex& idx) const;

  // 线段碰撞检测 (用于 A* 路径剪枝 & 轨迹安全校验)
  bool IsSegmentFree(const Vec3& a, const Vec3& b, double step_m = -1.0) const;

  GridIndex WorldToGrid(const Vec3& pt) const;
  Vec3 GridToWorld(const GridIndex& idx) const;

  int nx() const { return nx_; }
  int ny() const { return ny_; }
  int nz() const { return nz_; }
  double resolution() const { return res_; }
  const Vec3& min_bound() const { return min_bound_; }
  const Vec3& max_bound() const { return max_bound_; }

 private:
  std::size_t FlatIndex(const GridIndex& idx) const;

  Vec3 min_bound_;
  Vec3 max_bound_;
  double res_{0.25};
  int nx_{0};
  int ny_{0};
  int nz_{0};
  std::vector<uint8_t> data_;
};

}  // namespace uav_pc
