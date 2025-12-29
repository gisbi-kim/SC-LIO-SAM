#pragma once

#include <vector>

#include <Eigen/Dense>

#include <pcl/point_cloud.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/filters/voxel_grid.h>

#include "utility.h"  // PointType

namespace sc_lio_sam_ext {

struct DynamicFilterParams
{
    bool  enable      = false;  // master switch
    float voxel_leaf  = 0.30f;   // downsample previous scan for fast NN queries

    // Dynamic decision threshold: mark as dynamic if nn_dist > max(abs_dist_th, rel_dist_th * range)
    float abs_dist_th = 0.50f;   // meters
    float rel_dist_th = 0.05f;   // unitless (5% of range)

    int   k_nn        = 1;       // nearest neighbors to query (1 is enough)
};

/**
 * @brief Scan-to-scan time-consistency dynamic filter (no semantics).
 *
 * Pipeline:
 *   - Store a downsampled copy of the previous deskewed scan in its own local frame.
 *   - When a new scan arrives, use an external pose guess (cloudInfo.initialGuess*) to
 *     roughly align the previous scan into the current scan frame.
 *   - For each current point, do a nearest-neighbor query in the aligned previous scan.
 *     If the closest point is too far away, this current point is likely from a dynamic
 *     object (or an unstable surface) -> mark it as "picked" so it won't be selected
 *     as a corner/surface feature.
 *
 * Notes:
 *   - This is intentionally lightweight and designed to plug into FeatureExtraction.
 *   - It is NOT a perfect motion segmentation; it is a robustifier.
 */
class ScanDynamicFilter
{
public:
    explicit ScanDynamicFilter(const DynamicFilterParams& params = DynamicFilterParams());

    void setParams(const DynamicFilterParams& params);
    void reset();

    /**
     * @brief Mark dynamic points in-place (neighborPicked[i]=1) and update internal state.
     * @param current         Current deskewed scan (FeatureExtraction::extractedCloud)
     * @param T_w_cur         Pose of current scan start in a common frame (e.g., odom)
     * @param neighborPicked  Pointer to FeatureExtraction::cloudNeighborPicked (size >= current->size())
     * @param pointRange      Per-point range array (cloudInfo.pointRange)
     * @return number of points newly marked as dynamic
     */
    int filterAndUpdate(const pcl::PointCloud<PointType>::Ptr& current,
                        const Eigen::Affine3f& T_w_cur,
                        int* neighborPicked,
                        const std::vector<float>& pointRange);

private:
    DynamicFilterParams p_;

    bool has_prev_ = false;
    pcl::PointCloud<PointType>::Ptr prev_ds_; // downsampled previous scan (prev local frame)
    Eigen::Affine3f T_w_prev_ = Eigen::Affine3f::Identity();

    pcl::VoxelGrid<PointType> voxel_;
    pcl::KdTreeFLANN<PointType> kdtree_;
};

} // namespace sc_lio_sam_ext
