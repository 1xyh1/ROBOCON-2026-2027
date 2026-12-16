#include <cpu_bbs3d/voxelmaps.hpp>

namespace cpu {
void VoxelMaps::create_voxelmaps(const std::vector<Eigen::Vector3d> &points, int v_rate) {
  Eigen::Vector3d min = points.front(), max = points.front();
  for (const auto &point : points) {
    min = min.cwiseMin(point);
    max = max.cwiseMax(point);
  }
  levels_.clear();
  levels_.resize(max_level_ + 1);
  voxelmaps_res_.resize(max_level_ + 1);
  double resolution = min_level_res_;
  for (int level = 0; level <= max_level_; ++level, resolution *= v_rate) {
    auto &grid = levels_[level];
    voxelmaps_res_[level] = resolution;
    // The proposal uses one voxel of quantization tolerance at every scale;
    // the final metric is evaluated against measured points by GICP.
    constexpr int pad = 1;
    grid.origin = ((min.array() / resolution).floor().cast<int>() - pad).matrix();
    grid.dimensions = ((max.array() / resolution).floor().cast<int>() - grid.origin.array() + 1).matrix();
    const double volume = grid.dimensions.cast<double>().prod();
    if (volume <= 8.0 * points.size() * sizeof(Eigen::Vector4i))
      grid.dense.assign((static_cast<std::size_t>(volume) + 63) / 64, 0);
    for (const auto &point : points) {
      const Eigen::Vector3i cell = (point.array() / resolution).floor().cast<int>();
      for (int z = -pad; z <= 0; ++z)
        for (int y = -pad; y <= 0; ++y)
          for (int x = -pad; x <= 0; ++x) {
            const Eigen::Vector3i c = cell + Eigen::Vector3i(x,y,z);
            if (grid.dense.empty()) grid.sparse.insert(c);
            else {
              const auto bit = grid.index(c - grid.origin);
              grid.dense[bit / 64] |= std::uint64_t{1} << (bit % 64);
            }
          }
    }
  }
}
}  // namespace cpu

