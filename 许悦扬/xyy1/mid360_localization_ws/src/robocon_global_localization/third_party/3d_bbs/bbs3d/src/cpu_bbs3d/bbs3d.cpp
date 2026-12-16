#include <cpu_bbs3d/voxelmaps.hpp>
#include <cpu_bbs3d/bbs3d.hpp>
#include <cmath>
#include <array>
#include <map>

namespace cpu {
BBS3D::BBS3D()
: v_rate_(2.0),
  num_threads_(4),
  score_threshold_percentage_(0.0),
  use_timeout_(false),
  timeout_duration_(10000),
  has_timed_out_(false),
  has_localized_(false),
  voxelmaps_folder_name_("voxelmaps_coords") {
  inv_v_rate_ = 1.0 / v_rate_;
  min_rpy_ << -0.02, -0.02, 0.0;
  max_rpy_ << 0.02, 0.02, 2 * std::acos(-1.0);
}

BBS3D::~BBS3D() {}

void BBS3D::set_timeout_duration_in_msec(const int msec) {
  timeout_duration_ = std::chrono::milliseconds(msec);
}

void BBS3D::set_tar_points(const std::vector<Eigen::Vector3d>& points, double min_level_res, int max_level) {
  voxelmaps_ptr_.reset(new VoxelMaps);
  voxelmaps_ptr_->set_min_res(min_level_res);
  voxelmaps_ptr_->set_max_level(max_level);
  voxelmaps_ptr_->create_voxelmaps(points, v_rate_);
}

void BBS3D::set_src_points(const std::vector<Eigen::Vector3d>& points) {
  src_points_ = points;
}

void BBS3D::restrict_to_revisits(const std::vector<Eigen::Vector3d>& positions, double radius) {
  const auto &resolutions = voxelmaps_ptr_->voxelmaps_res_;
  revisit_cells_.assign(resolutions.size(), {});
  for (std::size_t level = 0; level < resolutions.size(); ++level) {
    const double width = resolutions[level];
    // Finer children inherit the selected cells. Including a whole boundary
    // cell permits starts between historical poses and beyond the nominal radius.
    if (width < radius / 2.0) continue;
    for (const auto &p : positions) {
      const Eigen::Vector3i lo = ((p.array() - radius) / width).floor().cast<int>();
      const Eigen::Vector3i hi = ((p.array() + radius) / width).floor().cast<int>();
      for (int x = lo.x(); x <= hi.x(); ++x)
        for (int y = lo.y(); y <= hi.y(); ++y)
          for (int z = lo.z(); z <= hi.z(); ++z) revisit_cells_[level].insert({x,y,z});
    }
  }
}

bool BBS3D::allowed_translation(const DiscreteTransformation<double>& pose) const {
  return revisit_cells_.empty() || revisit_cells_[pose.level].empty() ||
         revisit_cells_[pose.level].count({pose.x, pose.y, pose.z});
}

void BBS3D::set_trans_search_range(const std::vector<Eigen::Vector3d>& points) {
  // The minimum and maximum x, y, z values are selected from the 3D coordinate vector.
  Eigen::Vector3d min_xyz = Eigen::Vector3d::Constant(std::numeric_limits<double>::max());
  Eigen::Vector3d max_xyz = Eigen::Vector3d::Constant(std::numeric_limits<double>::lowest());

  for (const auto& point : points) {
    min_xyz = min_xyz.cwiseMin(point);
    max_xyz = max_xyz.cwiseMax(point);
  }

  set_trans_search_range(min_xyz, max_xyz);
}

void BBS3D::set_trans_search_range(const Eigen::Vector3d& min_xyz, const Eigen::Vector3d& max_xyz) {
  min_xyz_ = min_xyz;
  max_xyz_ = max_xyz;

  const int max_level = voxelmaps_ptr_->get_max_level();
  const double top_res = voxelmaps_ptr_->voxelmaps_res_[max_level];
  init_tx_range_ = std::make_pair<int, int>(std::floor(min_xyz.x() / top_res), std::ceil(max_xyz.x() / top_res));
  init_ty_range_ = std::make_pair<int, int>(std::floor(min_xyz.y() / top_res), std::ceil(max_xyz.y() / top_res));
  init_tz_range_ = std::make_pair<int, int>(std::floor(min_xyz.z() / top_res), std::ceil(max_xyz.z() / top_res));
}

void BBS3D::calc_angular_info(std::vector<AngularInfo>& ang_info_vec) {
  double max_norm = src_points_[0].norm();
  for (const auto& point : src_points_) {
    double norm = point.norm();
    if (norm > max_norm) {
      max_norm = norm;
    }
  }

  const int max_level = voxelmaps_ptr_->get_max_level();
  for (int i = max_level; i >= 0; i--) {
    const double cosine = 1 - (std::pow(voxelmaps_ptr_->voxelmaps_res_[i], 2) / std::pow(max_norm, 2)) * 0.5;
    double ori_res = std::acos(std::max(cosine, -1.0));
    ori_res = std::floor(ori_res * 10000) / 10000;
    Eigen::Vector3d rpy_res_temp;
    rpy_res_temp.x() = ori_res <= std::abs(max_rpy_.x() - min_rpy_.x()) ? ori_res : 0.0;
    rpy_res_temp.y() = ori_res <= std::abs(max_rpy_.y() - min_rpy_.y()) ? ori_res : 0.0;
    rpy_res_temp.z() = ori_res <= std::abs(max_rpy_.z() - min_rpy_.z()) ? ori_res : 0.0;

    Eigen::Vector3d max_rpy_piece;
    if (i == max_level) {
      max_rpy_piece = max_rpy_ - min_rpy_;
    } else {
      max_rpy_piece.x() = ang_info_vec[i + 1].rpy_res.x() != 0.0 ? ang_info_vec[i + 1].rpy_res.x() : max_rpy_.x() - min_rpy_.x();
      max_rpy_piece.y() = ang_info_vec[i + 1].rpy_res.y() != 0.0 ? ang_info_vec[i + 1].rpy_res.y() : max_rpy_.y() - min_rpy_.y();
      max_rpy_piece.z() = ang_info_vec[i + 1].rpy_res.z() != 0.0 ? ang_info_vec[i + 1].rpy_res.z() : max_rpy_.z() - min_rpy_.z();
    }

    // Angle division number
    Eigen::Vector3i num_division;
    num_division.x() = rpy_res_temp.x() == 0.0 ? 1 : std::ceil(max_rpy_piece.x() / rpy_res_temp.x());
    num_division.y() = rpy_res_temp.y() == 0.0 ? 1 : std::ceil(max_rpy_piece.y() / rpy_res_temp.y());
    num_division.z() = rpy_res_temp.z() == 0.0 ? 1 : std::ceil(max_rpy_piece.z() / rpy_res_temp.z());
    ang_info_vec[i].num_division = num_division;

    // Bisect an angle
    ang_info_vec[i].rpy_res.x() = num_division.x() == 1 ? 0.0 : max_rpy_piece.x() / num_division.x();
    ang_info_vec[i].rpy_res.y() = num_division.y() == 1 ? 0.0 : max_rpy_piece.y() / num_division.y();
    ang_info_vec[i].rpy_res.z() = num_division.z() == 1 ? 0.0 : max_rpy_piece.z() / num_division.z();

    ang_info_vec[i].min_rpy.x() = ang_info_vec[i].rpy_res.x() == 0.0 ? 0.0 : min_rpy_.x();
    ang_info_vec[i].min_rpy.y() = ang_info_vec[i].rpy_res.y() == 0.0 ? 0.0 : min_rpy_.y();
    ang_info_vec[i].min_rpy.z() = ang_info_vec[i].rpy_res.z() == 0.0 ? 0.0 : min_rpy_.z();
  }
}

std::vector<DiscreteTransformation<double>> BBS3D::create_init_transset(const AngularInfo& init_ang_info) {
  const int init_transset_size = (init_tx_range_.second - init_tx_range_.first + 1) * (init_ty_range_.second - init_ty_range_.first + 1) *
                                 (init_tz_range_.second - init_tz_range_.first + 1) * (init_ang_info.num_division.x()) *
                                 (init_ang_info.num_division.y()) * (init_ang_info.num_division.z());

  const int max_level = voxelmaps_ptr_->get_max_level();

  std::vector<DiscreteTransformation<double>> transset;
  transset.reserve(init_transset_size);
  for (int tx = init_tx_range_.first; tx <= init_tx_range_.second; tx++) {
    for (int ty = init_ty_range_.first; ty <= init_ty_range_.second; ty++) {
      for (int tz = init_tz_range_.first; tz <= init_tz_range_.second; tz++) {
        for (int roll = 0; roll < init_ang_info.num_division.x(); roll++) {
          for (int pitch = 0; pitch < init_ang_info.num_division.y(); pitch++) {
            for (int yaw = 0; yaw < init_ang_info.num_division.z(); yaw++) {
              transset.emplace_back(DiscreteTransformation<double>(0, max_level, tx, ty, tz, roll, pitch, yaw));
            }
          }
        }
      }
    }
  }
  return transset;
}

namespace {
using WeightedScan = std::vector<Eigen::Vector4i>;

WeightedScan rotated_voxels(const std::vector<Eigen::Vector3d> &scan,
                            const Eigen::Matrix3d &rotation, double resolution) {
  std::vector<std::array<int, 3>> cells;
  cells.reserve(scan.size());
  for (const auto &p : scan) {
    const Eigen::Vector3i v = ((rotation * p).array() / resolution).floor().cast<int>();
    cells.push_back({v.x(), v.y(), v.z()});
  }
  std::sort(cells.begin(), cells.end());
  WeightedScan weighted;
  for (std::size_t begin = 0; begin < cells.size();) {
    auto end = begin + 1;
    while (end < cells.size() && cells[end] == cells[begin]) ++end;
    const auto &v = cells[begin];
    weighted.emplace_back(v[0], v[1], v[2], static_cast<int>(end - begin));
    begin = end;
  }
  return weighted;
}
}  // namespace

void BBS3D::localize() {
  // Calc localize time limit
  const auto start_time = std::chrono::steady_clock::now();
  const auto time_limit = start_time + timeout_duration_;
  has_timed_out_ = false;

  best_score_ = 0;
  pose_candidates_.clear();
  candidate_overflow_ = false;
  std::vector<std::pair<int, Eigen::Matrix4d>> candidates;
  const int score_margin = static_cast<int>(std::ceil(src_points_.size() * 0.05));
  double scan_radius = 0.0;
  for (const auto &point : src_points_) scan_radius += point.squaredNorm();
  scan_radius = std::sqrt(scan_radius / src_points_.size());
  const int score_threshold = std::floor(src_points_.size() * score_threshold_percentage_);
  int best_score = score_threshold;
  DiscreteTransformation<double> best_trans(best_score);

  // Preapre initial transset
  const int max_level = voxelmaps_ptr_->get_max_level();
  std::vector<AngularInfo> ang_info_vec(max_level + 1);
  calc_angular_info(ang_info_vec);
  auto init_transset = create_init_transset(ang_info_vec[max_level]);
  auto remove_unvisited = [&](auto &batch) {
    if (!revisit_cells_.empty()) batch.erase(std::remove_if(batch.begin(), batch.end(),
        [&](const auto &pose) { return !allowed_translation(pose); }), batch.end());
  };
  remove_unvisited(init_transset);

  // Translation candidates differ by integer voxel offsets. Rotate and quantize
  // once per orientation; a collapsed cell retains every original point vote.
  std::map<std::array<int, 4>, WeightedScan> rotations;
  auto score_batch = [&](std::vector<DiscreteTransformation<double>> &batch, int level) {
    const auto &angles = ang_info_vec[level];
    std::vector<const WeightedScan *> scans;
    scans.reserve(batch.size());
    for (auto &candidate : batch) {
      auto [it, inserted] = rotations.try_emplace({level, candidate.roll, candidate.pitch, candidate.yaw});
      if (inserted) {
        const Eigen::Matrix3d rotation = candidate.create_matrix(1.0, angles.rpy_res, angles.min_rpy).block<3,3>(0,0);
        it->second = rotated_voxels(src_points_, rotation, voxelmaps_ptr_->voxelmaps_res_[level]);
      }
      scans.push_back(&it->second);
    }
    const auto &grid = voxelmaps_ptr_->levels_[level];
#pragma omp parallel for num_threads(num_threads_) if(num_threads_ > 1 && batch.size() >= 8u * num_threads_)
    for (std::size_t i = 0; i < batch.size(); ++i) {
      auto &candidate = batch[i];
      const Eigen::Vector3i offset(candidate.x, candidate.y, candidate.z);
      int hits = 0;
      for (const auto &cell : *scans[i])
        if (grid.contains(cell.head<3>() + offset)) hits += cell.w();
      candidate.score = hits;
    }
  };
  score_batch(init_transset, max_level);

  std::priority_queue<DiscreteTransformation<double>> trans_queue(init_transset.begin(), init_transset.end());

  while (!trans_queue.empty()) {
    if (use_timeout_ && std::chrono::steady_clock::now() > time_limit) {
      has_timed_out_ = true;
      break;
    }

    auto trans = trans_queue.top();
    trans_queue.pop();

    // pruning
    if (trans.score < std::max(score_threshold, best_score - score_margin)) {
      break;  // All remaining bounds in the max-heap are at most this one.
    }

    if (trans.is_leaf()) {
      if (trans.score > best_score) {
        best_trans = trans;
        best_score = trans.score;
      }
      candidates.erase(std::remove_if(candidates.begin(), candidates.end(), [&](const auto &value) {
        return value.first < best_score - score_margin;
      }), candidates.end());
      const Eigen::Matrix4d pose = trans.create_matrix(voxelmaps_ptr_->get_min_res(),
          ang_info_vec[0].rpy_res, ang_info_vec[0].min_rpy);
      auto same_region = std::find_if(candidates.begin(), candidates.end(), [&](const auto &value) {
        const Eigen::Matrix3d relative = pose.block<3, 3>(0, 0) * value.second.template block<3, 3>(0, 0).transpose();
        const double angle = std::acos(std::clamp((relative.trace() - 1.0) * 0.5, -1.0, 1.0));
        return (pose.block<3, 1>(0, 3) - value.second.template block<3, 1>(0, 3)).norm() + scan_radius * angle
            < candidate_separation_m_;
      });
      if (same_region == candidates.end()) candidates.emplace_back(trans.score, pose);
      else if (trans.score > same_region->first) *same_region = {trans.score, pose};
      if (candidates.size() > 16) {
        candidate_overflow_ = true;
        break;
      }
    } else {
      const int child_level = trans.level - 1;
      const Eigen::Vector3i& num_division = ang_info_vec[child_level].num_division;
      auto children = trans.branch(child_level, static_cast<int>(v_rate_), num_division);
      remove_unvisited(children);

      score_batch(children, child_level);

      for (const auto& child : children) {
        // pruning
        if (child.score < std::max(score_threshold, best_score - score_margin)) {
          continue;
        }

        trans_queue.push(child);
      }
    }
  }

  // Calc localization elapsed time
  const auto end_time = std::chrono::steady_clock::now();
  elapsed_time_ = std::chrono::duration_cast<std::chrono::nanoseconds>(end_time - start_time).count() / 1e6;

  // Not localized
  if (best_score == score_threshold || has_timed_out_) {
    has_localized_ = false;
    return;
  }

  double min_res = voxelmaps_ptr_->get_min_res();
  global_pose_ = best_trans.create_matrix(min_res, ang_info_vec[0].rpy_res, ang_info_vec[0].min_rpy);
  std::sort(candidates.begin(), candidates.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
  for (const auto &candidate : candidates) pose_candidates_.push_back(candidate.second);
  best_score_ = best_score;
  has_timed_out_ = false;
  has_localized_ = true;
}

}  // namespace cpu

