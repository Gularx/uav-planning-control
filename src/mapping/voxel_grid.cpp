#include "uav_pc/mapping/voxel_grid.hpp"

#include <algorithm>
#include <cmath>

namespace uav_pc {

VoxelGrid::VoxelGrid(const Vec3& min_bound, const Vec3& max_bound,
                     double resolution_m)
    : min_bound_(min_bound), max_bound_(max_bound), res_(resolution_m) {
  nx_ = std::max(1, static_cast<int>(std::ceil((max_bound_.x - min_bound_.x) / res_)));
  ny_ = std::max(1, static_cast<int>(std::ceil((max_bound_.y - min_bound_.y) / res_)));
  nz_ = std::max(1, static_cast<int>(std::ceil((max_bound_.z - min_bound_.z) / res_)));
  data_.assign(static_cast<std::size_t>(nx_) * ny_ * nz_, 0);
}

void VoxelGrid::Clear() { std::fill(data_.begin(), data_.end(), 0); }

void VoxelGrid::AddBoxObstacle(const BoxObstacle& box, double inflation_m) {
  const Vec3 infl{inflation_m, inflation_m, inflation_m};
  const GridIndex lo = WorldToGrid(box.min_pt - infl);
  const GridIndex hi = WorldToGrid(box.max_pt + infl);

  const int x0 = std::max(0, lo.x);
  const int y0 = std::max(0, lo.y);
  const int z0 = std::max(0, lo.z);
  const int x1 = std::min(nx_ - 1, hi.x);
  const int y1 = std::min(ny_ - 1, hi.y);
  const int z1 = std::min(nz_ - 1, hi.z);

  for (int x = x0; x <= x1; ++x) {
    for (int y = y0; y <= y1; ++y) {
      for (int z = z0; z <= z1; ++z) {
        data_[FlatIndex({x, y, z})] = 1;
      }
    }
  }
}

bool VoxelGrid::IsInside(const Vec3& pt) const {
  return pt.x >= min_bound_.x && pt.x <= max_bound_.x &&
         pt.y >= min_bound_.y && pt.y <= max_bound_.y &&
         pt.z >= min_bound_.z && pt.z <= max_bound_.z;
}

bool VoxelGrid::IsInside(const GridIndex& idx) const {
  return idx.x >= 0 && idx.x < nx_ && idx.y >= 0 && idx.y < ny_ &&
         idx.z >= 0 && idx.z < nz_;
}

bool VoxelGrid::IsOccupied(const GridIndex& idx) const {
  if (!IsInside(idx)) return true;
  return data_[FlatIndex(idx)] != 0;
}

bool VoxelGrid::IsOccupied(const Vec3& pt) const {
  if (!IsInside(pt)) return true;
  return IsOccupied(WorldToGrid(pt));
}

bool VoxelGrid::IsSegmentFree(const Vec3& a, const Vec3& b,
                              double step_m) const {
  const double step = (step_m > 0.0) ? step_m : (0.5 * res_);
  const double dist = (b - a).Norm();
  const int steps = std::max(1, static_cast<int>(std::ceil(dist / step)));
  for (int i = 0; i <= steps; ++i) {
    const double alpha = static_cast<double>(i) / static_cast<double>(steps);
    const Vec3 p = a + (b - a) * alpha;
    if (IsOccupied(p)) return false;
  }
  return true;
}

GridIndex VoxelGrid::WorldToGrid(const Vec3& pt) const {
  return {
      static_cast<int>(std::floor((pt.x - min_bound_.x) / res_)),
      static_cast<int>(std::floor((pt.y - min_bound_.y) / res_)),
      static_cast<int>(std::floor((pt.z - min_bound_.z) / res_)),
  };
}

Vec3 VoxelGrid::GridToWorld(const GridIndex& idx) const {
  return {
      min_bound_.x + (static_cast<double>(idx.x) + 0.5) * res_,
      min_bound_.y + (static_cast<double>(idx.y) + 0.5) * res_,
      min_bound_.z + (static_cast<double>(idx.z) + 0.5) * res_,
  };
}

std::size_t VoxelGrid::FlatIndex(const GridIndex& idx) const {
  return (static_cast<std::size_t>(idx.x) * ny_ + idx.y) * nz_ + idx.z;
}

}  // namespace uav_pc
