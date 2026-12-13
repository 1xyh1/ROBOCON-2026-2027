#include "simple_pgo.h"
#include "robocon_global_localization/gicp_matcher.hpp"
#include "robocon_global_localization/global_search.hpp"

#include <pcl/common/io.h>
#include <algorithm>
#include <chrono>

namespace rgl = robocon_global_localization;
namespace {
std::vector<Eigen::Vector3d> coarse_points(const rgl::Cloud::ConstPtr &cloud, float resolution) {
  pcl::VoxelGrid<pcl::PointXYZ> filter;
  filter.setInputCloud(cloud);
  filter.setLeafSize(resolution, resolution, resolution);
  rgl::Cloud reduced;
  filter.filter(reduced);
  std::vector<Eigen::Vector3d> result;
  result.reserve(reduced.size());
  for (const auto &point : reduced) result.emplace_back(point.x, point.y, point.z);
  return result;
}

// A single scan in a repeated corridor can fit a distant wall extremely well.
// A correction larger than a map voxel needs agreement from a recent turn,
// using scans which were not included in the historical target.
bool corroborated(const std::vector<KeyPoseWithCloud> &frames, std::size_t history_count, std::size_t anchor,
                  const rgl::MatchResult &match, const rgl::GicpMatcher &matcher,
                  const rgl::MatchConfig &settings, std::chrono::steady_clock::time_point deadline) {
  const auto &now = frames.back();
  const M3D measured_rotation = match.map_from_scan.block<3,3>(0,0).cast<double>();
  const V3D measured_position = match.map_from_scan.block<3,1>(0,3).cast<double>();
  const double angle = Eigen::AngleAxisd(measured_rotation * now.r_global.transpose()).angle();
  if ((measured_position - now.t_global).norm() + 2.0 * angle <= settings.voxel_m) return true;

  std::vector<double> distance(frames.size());
  for (std::size_t i=anchor+1; i<frames.size(); ++i)
    distance[i]=distance[i-1]+(frames[i].t_local-frames[i-1].t_local).norm();
  if (distance.back() <= 0.0 ||
      (measured_position-now.t_global).norm() > settings.voxel_m + 0.25*distance.back()) return false;

  const M3D map_from_local = measured_rotation * now.r_local.transpose();
  const V3D origin = measured_position - map_from_local * now.t_local;
  std::vector<std::size_t> witnesses;
  bool different_view = false;
  double next_distance = 1.0;
  for (std::size_t i=frames.size()-1; i>history_count && witnesses.size()<2;) {
    const auto &key = frames[--i];
    const double baseline = (key.t_local - now.t_local).norm();
    if (baseline < next_distance) continue;
    different_view |= Eigen::AngleAxisd(key.r_local.transpose()*now.r_local).angle() > 0.35;
    if (!witnesses.empty()) {
      const V3D first = frames[witnesses.front()].t_local - now.t_local;
      different_view |= first.normalized().cross(key.t_local - now.t_local).norm() > 0.5;
    }
    witnesses.push_back(i);
    next_distance = baseline + 1.0;
  }
  if (witnesses.size()!=2 || !different_view) return false;
  for (const auto i : witnesses) {
    const auto &key=frames[i];
    const double fraction=distance[i]/distance.back();
    const Eigen::Quaterniond adjusted = Eigen::Quaterniond(key.r_global).slerp(
        fraction,Eigen::Quaterniond(map_from_local*key.r_local));
    Eigen::Matrix4f seed=Eigen::Matrix4f::Identity();
    seed.block<3,3>(0,0)=adjusted.toRotationMatrix().cast<float>();
    seed.block<3,1>(0,3)=((1.0-fraction)*key.t_global + fraction*(map_from_local*key.t_local+origin)).cast<float>();
    auto scan=rgl::Cloud::Ptr(new rgl::Cloud);
    pcl::copyPointCloud(*key.body_cloud,*scan);
    const auto check=matcher.match(scan,{seed},deadline);
    if (!check.accepted) return false;
    const double translation=(check.map_from_scan.block<3,1>(0,3)-seed.block<3,1>(0,3)).norm();
    const double rotation=Eigen::AngleAxisf(check.map_from_scan.block<3,3>(0,0)*seed.block<3,3>(0,0).transpose()).angle();
    // Relative odometry over this short baseline can itself contain drift.
    if (translation > 2.0*settings.voxel_m || rotation > 0.05) return false;
  }
  return true;
}
}  // namespace

LoopSearchResult findLoop(const std::vector<KeyPoseWithCloud> &frames, std::size_t history_count,
                          double map_resolution) {
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
  auto target = rgl::Cloud::Ptr(new rgl::Cloud);
  for (std::size_t i = 0; i < history_count; ++i) {
    const auto &key = frames[i];
    const auto rotation = key.r_global.cast<float>().eval();
    const auto translation = key.t_global.cast<float>().eval();
    for (const auto &point : *key.body_cloud) {
      const Eigen::Vector3f world = rotation * point.getVector3fMap() + translation;
      target->emplace_back(world.x(), world.y(), world.z());
    }
  }
  const auto &current = frames.back();
  auto source = rgl::Cloud::Ptr(new rgl::Cloud);
  pcl::copyPointCloud(*current.body_cloud, *source);
  rgl::MatchConfig settings;
  settings.voxel_m = map_resolution;
  settings.max_correspondence_m = 0.50f;
  settings.minimum_observability_ratio = 0.01f;
  const auto minimum_points = static_cast<std::size_t>(settings.minimum_points);
  const float coarse_resolution = 3.0f * settings.voxel_m;
  const auto map_points = coarse_points(target, coarse_resolution);
  if (map_points.size() < minimum_points && coarse_points(target, settings.voxel_m).size() < minimum_points)
    return {{}, "insufficient_history_points"};
  auto query_points = coarse_points(source, coarse_resolution);
  std::vector<Eigen::Vector3d> nearby;
  std::copy_if(query_points.begin(), query_points.end(), std::back_inserter(nearby),
               [](const auto &p) { return p.squaredNorm() <= 20.0 * 20.0; });
  if (nearby.size() >= minimum_points) query_points = std::move(nearby);
  std::vector<Eigen::Vector3d> history;
  for (std::size_t i = 0; i < history_count; ++i) history.push_back(frames[i].t_global);
  rgl::GlobalSearch global(map_points, coarse_resolution, settings.max_correspondence_m);
  global.use_loop_search_budget(0.25, history);
  auto coarse = global.propose(query_points, current.r_local.transpose() * V3D::UnitZ(),
                                    deadline - std::chrono::seconds(1));
  if (coarse.rejection_reason) return {{}, coarse.rejection_reason};

  // Every coarse hypothesis contributes its own historical observations. An
  // aliased room remains a competitor even when far from predicted odometry.
  const auto end = frames.begin() + history_count;
  // A revisit may land just outside the basin of the discrete yaw proposal.
  // Test odometry as another seed, alongside every geometric competitor.
  if (std::any_of(frames.begin(), end, [&](const auto &key) {
        return (key.t_global - current.t_global).squaredNorm() <= 4.0;
      })) {
    Eigen::Matrix4f predicted = Eigen::Matrix4f::Identity();
    predicted.block<3,3>(0,0) = current.r_global.cast<float>();
    predicted.block<3,1>(0,3) = current.t_global.cast<float>();
    coarse.seeds.push_back(predicted);
  }
  std::vector<bool> selected(history_count, false);
  for (const auto &seed : coarse.seeds) {
    const V3D position = seed.block<3,1>(0,3).cast<double>();
    const auto anchor = std::min_element(frames.begin(), end, [&](const auto &a, const auto &b) {
      return (a.t_global - position).squaredNorm() < (b.t_global - position).squaredNorm();
    });
    for (std::size_t i = 0; i < history_count; ++i)
      if (std::abs(frames[i].time - anchor->time) <= 2.5 &&
          (frames[i].t_global - anchor->t_global).squaredNorm() <= 16.0) selected[i] = true;
  }
  auto fine = rgl::Cloud::Ptr(new rgl::Cloud);
  for (std::size_t i = 0; i < history_count; ++i) {
    if (!selected[i]) continue;
    const auto &key = frames[i];
    const auto rotation = key.r_global.cast<float>().eval();
    const auto translation = key.t_global.cast<float>().eval();
    for (const auto &point : *key.body_cloud) {
      const Eigen::Vector3f world = rotation * point.getVector3fMap() + translation;
      fine->emplace_back(world.x(), world.y(), world.z());
    }
  }
  if (fine->size() < minimum_points || coarse_points(fine, settings.voxel_m).size() < minimum_points)
    return {{}, "insufficient_history_points"};
  const rgl::GicpMatcher matcher(fine, settings);
  const auto match = matcher.match(source, coarse.seeds, deadline);
  if (!match.accepted) return {{}, match.rejection_reason};
  if (match.evaluated_seeds != coarse.seeds.size() || std::chrono::steady_clock::now() >= deadline) {
    return {{}, "loop_verification_timeout"};
  }

  // Anchor the verified global pose to an older keyframe. A loop factor
  // remains relative while new odometry keys are appended during the search.
  const V3D t = match.map_from_scan.block<3, 1>(0, 3).cast<double>();
  const M3D r = match.map_from_scan.block<3, 3>(0, 0).cast<double>();
  const auto anchor = std::min_element(frames.begin(), end, [&](const auto &a, const auto &b) {
    return (a.t_global - t).squaredNorm() < (b.t_global - t).squaredNorm();
  });
  const auto anchor_id = static_cast<std::size_t>(anchor - frames.begin());
  if (!corroborated(frames, history_count, anchor_id, match, matcher, settings, deadline))
    return {{}, "inconsistent_revisit_motion"};
  const double variance = std::max(1e-6, static_cast<double>(match.rmse_m * match.rmse_m));
  return {LoopPair{frames.size() - 1, anchor_id, anchor->r_global.transpose() * r,
                   anchor->r_global.transpose() * (t - anchor->t_global), variance,
                   match.rmse_m, match.overlap}, "accepted"};
}
