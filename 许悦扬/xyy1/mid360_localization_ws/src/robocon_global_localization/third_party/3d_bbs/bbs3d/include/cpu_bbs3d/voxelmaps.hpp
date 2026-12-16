#pragma once

#include <Eigen/Dense>
#include <cstdint>
#include <unordered_set>
#include <vector>

namespace cpu {
class VoxelMaps {
public:
  struct VectorHash {
    std::size_t operator()(const Eigen::Vector3i &cell) const {
      return (static_cast<std::uint32_t>(cell.x()) * 73856093u) ^
             (static_cast<std::uint32_t>(cell.y()) * 19349669u) ^
             (static_cast<std::uint32_t>(cell.z()) * 83492791u);
    }
  };

  struct Level {
    Eigen::Vector3i origin, dimensions;
    std::vector<std::uint64_t> dense;
    std::unordered_set<Eigen::Vector3i, VectorHash> sparse;

    bool contains(const Eigen::Vector3i &cell) const {
      if (dense.empty()) return sparse.count(cell) != 0;
      const Eigen::Vector3i p = cell - origin;
      if ((p.array() < 0).any() || (p.array() >= dimensions.array()).any()) return false;
      const auto bit = index(p);
      return (dense[bit / 64] >> (bit % 64)) & 1u;
    }

    std::size_t index(const Eigen::Vector3i &p) const {
      return (static_cast<std::size_t>(p.z()) * dimensions.y() + p.y()) * dimensions.x() + p.x();
    }
  };

  void set_min_res(double res) { min_level_res_ = res; }
  void set_max_level(int level) { max_level_ = level; }
  double get_min_res() const { return min_level_res_; }
  int get_max_level() const { return max_level_; }
  void create_voxelmaps(const std::vector<Eigen::Vector3d> &points, int v_rate);

  std::vector<Level> levels_;
  std::vector<double> voxelmaps_res_;

private:
  double min_level_res_ = 1.0;
  int max_level_ = 6;
};
}  // namespace cpu

