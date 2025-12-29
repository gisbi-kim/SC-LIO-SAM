#pragma once

#include <vector>
#include <Eigen/Dense>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/filters/voxel_grid.h>

namespace sc_lio_sam_ext {

using PointT = pcl::PointXYZI;
using CloudT = pcl::PointCloud<PointT>;

struct DynamicFilterParams
{
    bool  enable      = false;
    float voxel_leaf  = 0.30f;

    // mark dynamic if nn_dist > max(abs_dist_th, rel_dist_th * range)
    float abs_dist_th = 0.50f;
    float rel_dist_th = 0.05f;

    int   k_nn        = 1;
};

class ScanDynamicFilter
{
public:
    explicit ScanDynamicFilter(const DynamicFilterParams& params = DynamicFilterParams());

    void setParams(const DynamicFilterParams& params);
    void reset();

    int filterAndUpdate(const CloudT::Ptr& current,
                        const Eigen::Affine3f& T_w_cur,
                        int* neighborPicked,
                        const std::vector<float>& pointRange);

private:
    DynamicFilterParams p_;

    bool has_prev_ = false;
    CloudT::Ptr prev_ds_;                 // prev scan downsampled (prev local frame)
    Eigen::Affine3f T_w_prev_ = Eigen::Affine3f::Identity();

    pcl::VoxelGrid<PointT> voxel_;
    pcl::KdTreeFLANN<PointT> kdtree_;
};

} // namespace sc_lio_sam_ext
