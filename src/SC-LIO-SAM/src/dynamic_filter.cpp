#include "dynamic_filter.h"

#include <algorithm>

#include <pcl/common/transforms.h>

namespace sc_lio_sam_ext {

ScanDynamicFilter::ScanDynamicFilter(const DynamicFilterParams& params)
: prev_ds_(new pcl::PointCloud<PointType>())
{
    setParams(params);
}

void ScanDynamicFilter::setParams(const DynamicFilterParams& params)
{
    p_ = params;
    float leaf = std::max(p_.voxel_leaf, 0.01f);
    voxel_.setLeafSize(leaf, leaf, leaf);
}

void ScanDynamicFilter::reset()
{
    has_prev_ = false;
    prev_ds_->clear();
    T_w_prev_ = Eigen::Affine3f::Identity();
}

int ScanDynamicFilter::filterAndUpdate(const pcl::PointCloud<PointType>::Ptr& current,
                                      const Eigen::Affine3f& T_w_cur,
                                      int* neighborPicked,
                                      const std::vector<float>& pointRange)
{
    if (!p_.enable || !current) {
        // still update previous state if disabled? no, keep behavior simple
        if (current) {
            voxel_.setInputCloud(current);
            voxel_.filter(*prev_ds_);
            T_w_prev_ = T_w_cur;
            has_prev_ = true;
        }
        return 0;
    }

    // First frame: just initialize previous scan and return
    if (!has_prev_ || prev_ds_->empty()) {
        voxel_.setInputCloud(current);
        voxel_.filter(*prev_ds_);
        T_w_prev_ = T_w_cur;
        has_prev_ = true;
        return 0;
    }

    // Roughly align prev scan into current frame: p_cur = T_w_cur^{-1} * T_w_prev * p_prev
    const Eigen::Affine3f T_prev_to_cur = T_w_cur.inverse() * T_w_prev_;

    pcl::PointCloud<PointType>::Ptr prev_in_cur(new pcl::PointCloud<PointType>());
    pcl::transformPointCloud(*prev_ds_, *prev_in_cur, T_prev_to_cur.matrix());

    kdtree_.setInputCloud(prev_in_cur);

    const int cloudSize = static_cast<int>(current->size());
    int newlyMarked = 0;

    std::vector<int> nnIdx(std::max(p_.k_nn, 1));
    std::vector<float> nnSqDist(std::max(p_.k_nn, 1));

    for (int i = 0; i < cloudSize; ++i) {
        if (neighborPicked[i] != 0) continue;  // already invalid

        const PointType& pt = current->points[i];

        if (kdtree_.nearestKSearch(pt, std::max(p_.k_nn, 1), nnIdx, nnSqDist) <= 0)
            continue;

        float range = 0.f;
        if (i < static_cast<int>(pointRange.size())) range = pointRange[i];

        const float th = std::max(p_.abs_dist_th, p_.rel_dist_th * std::max(range, 1.0f));
        const float th2 = th * th;

        if (!nnSqDist.empty() && nnSqDist[0] > th2) {
            neighborPicked[i] = 1;
            ++newlyMarked;
        }
    }

    // Update previous state with current scan (downsample)
    voxel_.setInputCloud(current);
    voxel_.filter(*prev_ds_);
    T_w_prev_ = T_w_cur;
    has_prev_ = true;

    return newlyMarked;
}

} // namespace sc_lio_sam_ext
