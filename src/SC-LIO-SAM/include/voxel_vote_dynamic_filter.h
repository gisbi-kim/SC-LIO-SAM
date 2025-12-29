#pragma once

#include <deque>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include <Eigen/Dense>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/common/transforms.h>

namespace sc_lio_sam_ext {

using PointT = pcl::PointXYZI;
using CloudT = pcl::PointCloud<PointT>;

struct VoxelVoteParams {
  bool  enable = false;

  // 投票窗口：最近多少帧
  int   history_scans = 40;
  // 预热帧：前几帧只积累投票，不做剔除
  int   warmup_scans  = 10;

  // 体素大小（越大越稳但越粗，Mulran 建议 0.8~1.5）
  float voxel_size = 1.0f;

  // 稳定阈值：某 voxel 在最近窗口内出现次数 < min_votes -> 动态/不可靠
  int   min_votes = 3;

  // 只对近处更严格（可选，0 表示不过滤距离）
  float max_range = 0.0f;  // e.g. 40.0f

  // 删爆保护：本帧剔除比例超过这个值就回滚（防止 edge=0）
  float max_remove_ratio = 0.10f; // 10%
};

class VoxelVoteDynamicFilter {
public:
  VoxelVoteDynamicFilter();

  void setParams(const VoxelVoteParams& p);
  void reset();

  // neighborPicked[i]=1 表示剔除
  int filterAndUpdate(const CloudT::Ptr& current_lidar,
                      const Eigen::Affine3f& T_w_cur,
                      int* neighborPicked,
                      const std::vector<float>& pointRange);

private:
  struct Key {
    int x, y, z;
    bool operator==(const Key& o) const { return x==o.x && y==o.y && z==o.z; }
  };

  struct KeyHash {
    size_t operator()(const Key& k) const {
      // 简单 hash，够用
      size_t h1 = std::hash<int>{}(k.x);
      size_t h2 = std::hash<int>{}(k.y);
      size_t h3 = std::hash<int>{}(k.z);
      return h1 ^ (h2 * 1315423911u) ^ (h3 * 2654435761u);
    }
  };

  Key pointToKey(const Eigen::Vector3f& pw) const;

  void updateVotes(const CloudT::Ptr& current_lidar,
                   const Eigen::Affine3f& T_w_cur);

private:
  VoxelVoteParams p_;
  int frame_count_ = 0;

  // 体素下采样，用于“更新投票”时减少重复
  pcl::VoxelGrid<PointT> voxel_;

  // counts：窗口内每个 voxel 出现次数
  std::unordered_map<Key, int, KeyHash> counts_;
  // 每帧出现过哪些 voxel（用于窗口滑动时 decrement）
  std::deque<std::vector<Key>> frame_keys_;
};

} // namespace sc_lio_sam_ext
