#include "simple_pgo.h"
#include <algorithm>
#include <chrono>

LoopSearchResult findLoop(const std::vector<KeyPoseWithCloud> &frames, std::size_t history_count,
                          double map_resolution);

SimplePGO::SimplePGO(const Config &config) : m_config(config)
{
    gtsam::ISAM2Params isam2_params;
    isam2_params.relinearizeThreshold = 0.01;
    isam2_params.relinearizeSkip = 1;
    m_isam2 = std::make_shared<gtsam::ISAM2>(isam2_params);
    m_initial_values.clear();
    m_graph.resize(0);
    m_r_offset.setIdentity();
    m_t_offset.setZero();

}

bool SimplePGO::isKeyPose(const PoseWithTime &pose)
{
    if (m_key_poses.size() == 0)
        return true;
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    double delta_trans = (pose.t - last_item.t_local).norm();
    double delta_deg = Eigen::Quaterniond(pose.r).angularDistance(Eigen::Quaterniond(last_item.r_local)) * 57.324;
    if (delta_trans > m_config.key_pose_delta_trans || delta_deg > m_config.key_pose_delta_deg)
        return true;
    return false;
}
bool SimplePGO::addKeyPose(const CloudWithPose &cloud_with_pose)
{
    bool is_key_pose = isKeyPose(cloud_with_pose.pose);
    if (!is_key_pose)
        return false;
    size_t idx = m_key_poses.size();
    M3D init_r = m_r_offset * cloud_with_pose.pose.r;
    V3D init_t = m_r_offset * cloud_with_pose.pose.t + m_t_offset;
    // 添加初始值
    m_initial_values.insert(idx, gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)));
    if (idx == 0)
    {
        // 添加先验约束
        gtsam::noiseModel::Diagonal::shared_ptr noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Ones() * 1e-12);
        m_graph.add(gtsam::PriorFactor<gtsam::Pose3>(idx, gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)), noise));
    }
    else
    {
        // 添加里程计约束
        const KeyPoseWithCloud &last_item = m_key_poses.back();
        M3D r_between = last_item.r_local.transpose() * cloud_with_pose.pose.r;
        V3D t_between = last_item.r_local.transpose() * (cloud_with_pose.pose.t - last_item.t_local);
        gtsam::noiseModel::Diagonal::shared_ptr noise = gtsam::noiseModel::Diagonal::Variances((gtsam::Vector(6) << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-6).finished());
        m_graph.add(gtsam::BetweenFactor<gtsam::Pose3>(idx - 1, idx, gtsam::Pose3(gtsam::Rot3(r_between), gtsam::Point3(t_between)), noise));
    }
    KeyPoseWithCloud item;
    item.time = cloud_with_pose.pose.second;
    item.r_local = cloud_with_pose.pose.r;
    item.t_local = cloud_with_pose.pose.t;
    item.body_cloud = cloud_with_pose.cloud;
    item.r_global = init_r;
    item.t_global = init_t;
    m_key_poses.push_back(item);
    return true;
}

CloudType::Ptr SimplePGO::getSubMap(int idx, int half_range, double resolution)
{
    assert(idx >= 0 && idx < static_cast<int>(m_key_poses.size()));
    int min_idx = std::max(0, idx - half_range);
    int max_idx = std::min(static_cast<int>(m_key_poses.size()) - 1, idx + half_range);

    CloudType::Ptr ret(new CloudType);
    for (int i = min_idx; i <= max_idx; i++)
    {

        CloudType::Ptr body_cloud = m_key_poses[i].body_cloud;
        CloudType::Ptr global_cloud(new CloudType);
        pcl::transformPointCloud(*body_cloud, *global_cloud, m_key_poses[i].t_global, Eigen::Quaterniond(m_key_poses[i].r_global));
        *ret += *global_cloud;
    }
    if (resolution > 0)
    {
        pcl::VoxelGrid<PointType> voxel_grid;
        voxel_grid.setLeafSize(resolution, resolution, resolution);
        voxel_grid.setInputCloud(ret);
        voxel_grid.filter(*ret);
    }
    return ret;
}

void SimplePGO::searchForLoopPairs()
{
    const std::size_t count = m_key_poses.size();
    if (count < 3 || count == m_searched_key_count || m_pending_loop.valid())
        return;

    const double stamp = m_key_poses.back().time;
    if (!m_history_pairs.empty() &&
        stamp - m_key_poses[m_history_pairs.back().second].time < m_config.min_loop_detect_duration)
        return;

    // Exclude the current and immediately preceding keyframes, even when there
    // was a long stationary pause. Only older scans build the loop target.
    const auto history_end = std::upper_bound(m_key_poses.begin(), m_key_poses.end() - 2,
        stamp - m_config.loop_time_tresh,
        [](double time, const KeyPoseWithCloud &key) { return time < key.time; });
    const auto history_count = static_cast<std::size_t>(history_end - m_key_poses.begin());
    if (history_count == 0)
        return;
    m_searched_key_count = count;
    m_pending_loop = std::async(std::launch::async, findLoop, m_key_poses, history_count,
                                m_config.submap_resolution);
}

std::optional<LoopSearchResult> SimplePGO::collectLoop(bool wait)
{
    if (!m_pending_loop.valid() ||
        (!wait && m_pending_loop.wait_for(std::chrono::seconds(0)) != std::future_status::ready))
        return std::nullopt;
    auto result = m_pending_loop.get();
    if (result.pair && !m_history_pairs.empty()) {
        // The previous accepted cross-link already anchored this trajectory.
        // Check the new edge against that odometry cycle before iSAM2 can deform the map.
        const auto &loop = *result.pair;
        const auto &target = m_key_poses[loop.target_id];
        const auto &source = m_key_poses[loop.source_id];
        const V3D measured_t = target.r_global * loop.t_offset + target.t_global;
        const M3D measured_r = target.r_global * loop.r_offset;
        const auto previous = m_history_pairs.back().second;
        double travel = 0.0;
        for (auto i = previous + 1; i <= loop.source_id; ++i)
            travel += (m_key_poses[i].t_local - m_key_poses[i-1].t_local).norm();
        // One map voxel plus the accumulated local motion budget since that anchor.
        const double budget = m_config.submap_resolution + 0.01 * travel;
        const double innovation = (measured_t-source.t_global).norm() +
                                  2.0*Eigen::AngleAxisd(measured_r*source.r_global.transpose()).angle();
        if (innovation > budget) return LoopSearchResult{{}, "inconsistent_odometry_cycle"};
    }
    if (result.pair)
    {
        m_cache_pairs.push_back(*result.pair);
        m_history_pairs.emplace_back(result.pair->target_id, result.pair->source_id);
    }
    return result;
}

void SimplePGO::smoothAndUpdate()
{
    bool has_loop = !m_cache_pairs.empty();
    // 添加回环因子
    if (has_loop)
    {
        for (LoopPair &pair : m_cache_pairs)
        {
            m_graph.add(gtsam::BetweenFactor<gtsam::Pose3>(pair.target_id, pair.source_id,
                                                           gtsam::Pose3(gtsam::Rot3(pair.r_offset),
                                                                        gtsam::Point3(pair.t_offset)),
                                                           gtsam::noiseModel::Robust::Create(
                                                               gtsam::noiseModel::mEstimator::Huber::Create(1.345),
                                                               gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Ones() * pair.score))));
        }
        std::vector<LoopPair>().swap(m_cache_pairs);
    }
    // smooth and mapping
    m_isam2->update(m_graph, m_initial_values);
    m_isam2->update();
    if (has_loop)
    {
        m_isam2->update();
        m_isam2->update();
        m_isam2->update();
        m_isam2->update();
    }
    m_graph.resize(0);
    m_initial_values.clear();

    // update key poses
    gtsam::Values estimate_values = m_isam2->calculateBestEstimate();
    for (size_t i = 0; i < m_key_poses.size(); i++)
    {
        gtsam::Pose3 pose = estimate_values.at<gtsam::Pose3>(i);
        m_key_poses[i].r_global = pose.rotation().matrix().cast<double>();
        m_key_poses[i].t_global = pose.translation().matrix().cast<double>();
    }
    // update offset
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    m_r_offset = last_item.r_global * last_item.r_local.transpose();
    m_t_offset = last_item.t_global - m_r_offset * last_item.t_local;
}
