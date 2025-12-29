#include "voxel_vote_dynamic_filter.h"
#include <algorithm>
#include <cmath>

namespace sc_lio_sam_ext {

VoxelVoteDynamicFilter::VoxelVoteDynamicFilter() {
  setParams(VoxelVoteParams());
}

void VoxelVoteDynamicFilter::setParams(const VoxelVoteParams& p) {
  p_ = p;
  float vs = std::max(p_.voxel_size, 0.05f);
  voxel_.setLeafSize(vs, vs, vs);
}

void VoxelVoteDynamicFilter::reset() {
  frame_count_ = 0;
  counts_.clear();
  frame_keys_.clear();
}

VoxelVoteDynamicFilter::Key VoxelVoteDynamicFilter::pointToKey(const Eigen::Vector3f& pw) const {
  const float vs = std::max(p_.voxel_size, 0.05f);
  return Key{
    (int)std::floor(pw.x() / vs),
    (int)std::floor(pw.y() / vs),
    (int)std::floor(pw.z() / vs)
  };
}

void VoxelVoteDynamicFilter::updateVotes(const CloudT::Ptr& current_lidar,
                                         const Eigen::Affine3f& T_w_cur)
{
  // 1) 变换到世界系
  CloudT::Ptr cur_w(new CloudT());
  pcl::transformPointCloud(*current_lidar, *cur_w, T_w_cur.matrix());

  // 2) 下采样后更新 voxel 投票（避免同一帧同一 voxel 计很多次）
  CloudT::Ptr cur_w_ds(new CloudT());
  voxel_.setInputCloud(cur_w);
  voxel_.filter(*cur_w_ds);

  std::unordered_set<Key, KeyHash> uniq;
  uniq.reserve(cur_w_ds->size());

  std::vector<Key> keys_this_frame;
  keys_this_frame.reserve(cur_w_ds->size());

  for (const auto& p : cur_w_ds->points) {
    Eigen::Vector3f pw(p.x, p.y, p.z);
    Key k = pointToKey(pw);
    if (uniq.insert(k).second) {
      keys_this_frame.push_back(k);
      counts_[k] += 1;
    }
  }

  frame_keys_.push_back(std::move(keys_this_frame));

  // 3) 滑动窗口：超过 history_scans 就把最老一帧的 voxel 次数减掉
  const int H = std::max(p_.history_scans, 1);
  while ((int)frame_keys_.size() > H) {
    const auto& old_keys = frame_keys_.front();
    for (const auto& k : old_keys) {
      auto it = counts_.find(k);
      if (it == counts_.end()) continue;
      it->second -= 1;
      if (it->second <= 0) counts_.erase(it);
    }
    frame_keys_.pop_front();
  }
}

int VoxelVoteDynamicFilter::filterAndUpdate(const CloudT::Ptr& current_lidar,
                                            const Eigen::Affine3f& T_w_cur,
                                            int* neighborPicked,
                                            const std::vector<float>& pointRange)
{
  if (!current_lidar) return 0;

  frame_count_++;

  // 无论 enable 与否，都先更新投票（这样你运行中开关也能立即生效）
  updateVotes(current_lidar, T_w_cur);

  if (!p_.enable) return 0;

  // 预热阶段：先把投票“养起来”，不剔除
  if ((int)frame_keys_.size() < std::max(p_.warmup_scans, 1)) {
    return 0;
  }

  const int cloudSize = (int)current_lidar->size();
  int removed = 0;

  std::vector<int> marked_idx;
  marked_idx.reserve(1024);

  // 逐点判断：voxel 票数 < min_votes -> 动态/不可靠
  for (int i = 0; i < cloudSize; ++i) {
    if (neighborPicked[i] != 0) continue;

    float r = 0.f;
    if (i < (int)pointRange.size()) r = pointRange[i];

    if (p_.max_range > 0.0f && r > p_.max_range) {
      continue; // 远处不做动态剔除（更稳）
    }

    const PointT& p = current_lidar->points[i];
    Eigen::Vector3f v(p.x, p.y, p.z);
    v = T_w_cur * v;

    Key k = pointToKey(v);

    int c = 0;
    auto it = counts_.find(k);
    if (it != counts_.end()) c = it->second;

    if (c < std::max(p_.min_votes, 1)) {
      neighborPicked[i] = 1;
      marked_idx.push_back(i);
      removed++;
    }
  }

  // 删爆保护：剔除比例过高就回滚本帧剔除
  const double ratio = cloudSize > 0 ? (double)removed / (double)cloudSize : 0.0;
  if (ratio > std::max(0.0f, p_.max_remove_ratio)) {
    for (int idx : marked_idx) neighborPicked[idx] = 0;
    return 0;
  }

  return removed;
}

} // namespace sc_lio_sam_ext
