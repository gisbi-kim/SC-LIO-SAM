#include "utility.h"
#include "lio_sam/cloud_info.h"
#include "voxel_vote_dynamic_filter.h"

#include <pcl/kdtree/kdtree_flann.h>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <vector>

class FeatureExtraction : public ParamServer
{
public:
    ros::Subscriber subLaserCloudInfo;

    ros::Publisher pubLaserCloudInfo;
    ros::Publisher pubCornerPoints;
    ros::Publisher pubSurfacePoints;

    pcl::PointCloud<PointType>::Ptr extractedCloud;
    pcl::PointCloud<PointType>::Ptr cornerCloud;
    pcl::PointCloud<PointType>::Ptr surfaceCloud;

    pcl::VoxelGrid<PointType> downSizeFilter;

    lio_sam::cloud_info cloudInfo;
    std_msgs::Header cloudHeader;

    // per-point metrics
    float *cloudCurvature = nullptr;   // 面点指标：l0/(l0+l1+l2) 越小越平
    float *cloudLinearity = nullptr;   // 角点指标：(l2-l1)/l2 越大越像线
    int   *cloudNeighborPicked = nullptr;
    int   *cloudLabel = nullptr;

    // dynamic filter
    sc_lio_sam_ext::VoxelVoteDynamicFilter voteDyn;

    // PCA feature params
    int   pcaK = 15;
    float edgeLinearityTh = 0.85f;
    float surfCurvTh      = 0.03f;

public:
    FeatureExtraction()
    {
        subLaserCloudInfo = nh.subscribe<lio_sam::cloud_info>(
            "lio_sam/deskew/cloud_info", 1,
            &FeatureExtraction::laserCloudInfoHandler, this,
            ros::TransportHints().tcpNoDelay());

        pubLaserCloudInfo = nh.advertise<lio_sam::cloud_info>("lio_sam/feature/cloud_info", 1);
        pubCornerPoints   = nh.advertise<sensor_msgs::PointCloud2>("lio_sam/feature/cloud_corner", 1);
        pubSurfacePoints  = nh.advertise<sensor_msgs::PointCloud2>("lio_sam/feature/cloud_surface", 1);

        // Optional: dynamic object filtering
        sc_lio_sam_ext::VoxelVoteParams vp;
        nh.param<bool> ("lio_sam/dynamic_filter/enable", vp.enable, false);
        nh.param<int>  ("lio_sam/dynamic_filter/history_scans", vp.history_scans, 40);
        nh.param<int>  ("lio_sam/dynamic_filter/warmup_scans", vp.warmup_scans, 10);
        nh.param<float>("lio_sam/dynamic_filter/voxel_size", vp.voxel_size, 1.0f);
        nh.param<int>  ("lio_sam/dynamic_filter/min_votes", vp.min_votes, 3);
        nh.param<float>("lio_sam/dynamic_filter/max_range", vp.max_range, 0.0f);
        nh.param<float>("lio_sam/dynamic_filter/max_remove_ratio", vp.max_remove_ratio, 0.10f);
        voteDyn.setParams(vp);

        ROS_WARN_STREAM("[DynamicFilterVote] enable=" << vp.enable
            << " H=" << vp.history_scans
            << " warmup=" << vp.warmup_scans
            << " voxel=" << vp.voxel_size
            << " min_votes=" << vp.min_votes
            << " max_range=" << vp.max_range
            << " max_remove_ratio=" << vp.max_remove_ratio);

        // PCA feature params
        nh.param<int>  ("lio_sam/feature/pca_k", pcaK, 15);
        nh.param<float>("lio_sam/feature/edge_linearity_th", edgeLinearityTh, 0.85f);
        nh.param<float>("lio_sam/feature/surf_curv_th", surfCurvTh, 0.03f);

        ROS_WARN_STREAM("[PCAFeature] k=" << pcaK
            << " edge_linearity_th=" << edgeLinearityTh
            << " surf_curv_th=" << surfCurvTh);

        initializationValue();
    }

    ~FeatureExtraction()
    {
        delete[] cloudCurvature;
        delete[] cloudLinearity;
        delete[] cloudNeighborPicked;
        delete[] cloudLabel;
    }

    void initializationValue()
    {
        downSizeFilter.setLeafSize(odometrySurfLeafSize, odometrySurfLeafSize, odometrySurfLeafSize);

        extractedCloud.reset(new pcl::PointCloud<PointType>());
        cornerCloud.reset(new pcl::PointCloud<PointType>());
        surfaceCloud.reset(new pcl::PointCloud<PointType>());

        const int cap = N_SCAN * Horizon_SCAN;
        cloudCurvature       = new float[cap];
        cloudLinearity       = new float[cap];
        cloudNeighborPicked  = new int[cap];
        cloudLabel           = new int[cap];
    }

    void laserCloudInfoHandler(const lio_sam::cloud_infoConstPtr& msgIn)
    {
        cloudInfo = *msgIn;
        cloudHeader = msgIn->header;
        pcl::fromROSMsg(msgIn->cloud_deskewed, *extractedCloud);

        calculatePCAFeatures();
        markOccludedPoints();

        // --- Dynamic filter (optional) ---
        Eigen::Affine3f T_w_cur = Eigen::Affine3f::Identity();
        if (cloudInfo.odomAvailable) {
            T_w_cur = pcl::getTransformation(
                cloudInfo.initialGuessX, cloudInfo.initialGuessY, cloudInfo.initialGuessZ,
                cloudInfo.initialGuessRoll, cloudInfo.initialGuessPitch, cloudInfo.initialGuessYaw);
        }

        int removed = voteDyn.filterAndUpdate(extractedCloud, T_w_cur, cloudNeighborPicked, cloudInfo.pointRange);
        ROS_INFO_STREAM_THROTTLE(1.0,
            "[DynamicFilterVote] removed=" << removed << " / " << extractedCloud->size()
            << " (" << (extractedCloud->empty()?0.0:100.0*double(removed)/double(extractedCloud->size())) << "%)");

        extractFeatures();
        publishFeatureCloud();
    }

    void calculatePCAFeatures()
    {
        const int cloudSize = (int)extractedCloud->size();
        if (cloudSize <= 0) return;

        pcl::KdTreeFLANN<PointType> kdtree;
        kdtree.setInputCloud(extractedCloud);

        const int k = std::max(5, pcaK);
        std::vector<int> idx(k);
        std::vector<float> dist2(k);

        // reset
        for (int i = 0; i < cloudSize; ++i) {
            cloudCurvature[i] = 0.0f;
            cloudLinearity[i] = 0.0f;
            cloudNeighborPicked[i] = 0;
            cloudLabel[i] = 0;
        }

        for (int i = 0; i < cloudSize; ++i)
        {
            if (kdtree.nearestKSearch(extractedCloud->points[i], k, idx, dist2) < k)
                continue;

            Eigen::Vector3f mu(0,0,0);
            for (int j = 0; j < k; ++j) {
                const auto &p = extractedCloud->points[idx[j]];
                mu += Eigen::Vector3f(p.x, p.y, p.z);
            }
            mu /= float(k);

            Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
            for (int j = 0; j < k; ++j) {
                const auto &p = extractedCloud->points[idx[j]];
                Eigen::Vector3f d(p.x, p.y, p.z);
                d -= mu;
                cov += d * d.transpose();
            }
            cov /= float(k);

            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
            Eigen::Vector3f eval = es.eigenvalues(); // λ0<=λ1<=λ2

            float l0 = std::max(eval(0), 1e-9f);
            float l1 = std::max(eval(1), 1e-9f);
            float l2 = std::max(eval(2), 1e-9f);

            cloudCurvature[i] = l0 / (l0 + l1 + l2);
            cloudLinearity[i] = (l2 - l1) / l2;
        }
    }

    void markOccludedPoints()
    {
        int cloudSize = extractedCloud->points.size();
        for (int i = 5; i < cloudSize - 6; ++i)
        {
            float depth1 = cloudInfo.pointRange[i];
            float depth2 = cloudInfo.pointRange[i+1];
            int columnDiff = std::abs(int(cloudInfo.pointColInd[i+1] - cloudInfo.pointColInd[i]));

            if (columnDiff < 10){
                if (depth1 - depth2 > 0.3){
                    cloudNeighborPicked[i - 5] = 1;
                    cloudNeighborPicked[i - 4] = 1;
                    cloudNeighborPicked[i - 3] = 1;
                    cloudNeighborPicked[i - 2] = 1;
                    cloudNeighborPicked[i - 1] = 1;
                    cloudNeighborPicked[i]     = 1;
                }else if (depth2 - depth1 > 0.3){
                    cloudNeighborPicked[i + 1] = 1;
                    cloudNeighborPicked[i + 2] = 1;
                    cloudNeighborPicked[i + 3] = 1;
                    cloudNeighborPicked[i + 4] = 1;
                    cloudNeighborPicked[i + 5] = 1;
                    cloudNeighborPicked[i + 6] = 1;
                }
            }

            float diff1 = std::abs(float(cloudInfo.pointRange[i-1] - cloudInfo.pointRange[i]));
            float diff2 = std::abs(float(cloudInfo.pointRange[i+1] - cloudInfo.pointRange[i]));
            if (diff1 > 0.02 * cloudInfo.pointRange[i] && diff2 > 0.02 * cloudInfo.pointRange[i])
                cloudNeighborPicked[i] = 1;
        }
    }

    void extractFeatures()
    {
        cornerCloud->clear();
        surfaceCloud->clear();

        pcl::PointCloud<PointType>::Ptr surfaceCloudScan(new pcl::PointCloud<PointType>());
        pcl::PointCloud<PointType>::Ptr surfaceCloudScanDS(new pcl::PointCloud<PointType>());

        for (int i = 0; i < N_SCAN; i++)
        {
            surfaceCloudScan->clear();

            for (int j = 0; j < 6; j++)
            {
                int sp = (cloudInfo.startRingIndex[i] * (6 - j) + cloudInfo.endRingIndex[i] * j) / 6;
                int ep = (cloudInfo.startRingIndex[i] * (5 - j) + cloudInfo.endRingIndex[i] * (j + 1)) / 6 - 1;
                if (sp >= ep) continue;

                std::vector<int> segIdx;
                segIdx.reserve(ep - sp + 1);
                for (int k = sp; k <= ep; ++k) segIdx.push_back(k);

                // ---- corners: high linearity ----
                std::sort(segIdx.begin(), segIdx.end(),
                          [&](int a, int b){ return cloudLinearity[a] > cloudLinearity[b]; });

                int pickedCorner = 0;
                for (int kk = 0; kk < (int)segIdx.size(); ++kk)
                {
                    int ind = segIdx[kk];
                    if (cloudNeighborPicked[ind] == 0 && cloudLinearity[ind] > edgeLinearityTh)
                    {
                        if (++pickedCorner <= 20) {
                            cloudLabel[ind] = 1;
                            cornerCloud->push_back(extractedCloud->points[ind]);
                        } else break;

                        cloudNeighborPicked[ind] = 1;

                        for (int l = 1; l <= 5; l++) {
                            int id2 = ind + l;
                            if (id2 >= (int)extractedCloud->size()) break;
                            int columnDiff = std::abs(int(cloudInfo.pointColInd[id2] - cloudInfo.pointColInd[id2 - 1]));
                            if (columnDiff > 10) break;
                            cloudNeighborPicked[id2] = 1;
                        }
                        for (int l = -1; l >= -5; l--) {
                            int id2 = ind + l;
                            if (id2 < 0) break;
                            int columnDiff = std::abs(int(cloudInfo.pointColInd[id2] - cloudInfo.pointColInd[id2 + 1]));
                            if (columnDiff > 10) break;
                            cloudNeighborPicked[id2] = 1;
                        }
                    }
                }

                // ---- surfaces: low curvature ----
                std::sort(segIdx.begin(), segIdx.end(),
                          [&](int a, int b){ return cloudCurvature[a] < cloudCurvature[b]; });

                for (int kk = 0; kk < (int)segIdx.size(); ++kk)
                {
                    int ind = segIdx[kk];
                    if (cloudNeighborPicked[ind] == 0 && cloudCurvature[ind] < surfCurvTh)
                    {
                        cloudLabel[ind] = -1;
                        cloudNeighborPicked[ind] = 1;

                        for (int l = 1; l <= 5; l++) {
                            int id2 = ind + l;
                            if (id2 >= (int)extractedCloud->size()) break;
                            int columnDiff = std::abs(int(cloudInfo.pointColInd[id2] - cloudInfo.pointColInd[id2 - 1]));
                            if (columnDiff > 10) break;
                            cloudNeighborPicked[id2] = 1;
                        }
                        for (int l = -1; l >= -5; l--) {
                            int id2 = ind + l;
                            if (id2 < 0) break;
                            int columnDiff = std::abs(int(cloudInfo.pointColInd[id2] - cloudInfo.pointColInd[id2 + 1]));
                            if (columnDiff > 10) break;
                            cloudNeighborPicked[id2] = 1;
                        }
                    }
                }

                // ---- rest as surface candidates ----
                for (int k = sp; k <= ep; k++) {
                    if (cloudLabel[k] <= 0)
                        surfaceCloudScan->push_back(extractedCloud->points[k]);
                }
            }

            surfaceCloudScanDS->clear();
            downSizeFilter.setInputCloud(surfaceCloudScan);
            downSizeFilter.filter(*surfaceCloudScanDS);
            *surfaceCloud += *surfaceCloudScanDS;
        }
    }

    void freeCloudInfoMemory()
    {
        cloudInfo.startRingIndex.clear();
        cloudInfo.endRingIndex.clear();
        cloudInfo.pointColInd.clear();
        cloudInfo.pointRange.clear();
    }

    void publishFeatureCloud()
    {
        freeCloudInfoMemory();
        cloudInfo.cloud_corner  = publishCloud(&pubCornerPoints,  cornerCloud,  cloudHeader.stamp, lidarFrame);
        cloudInfo.cloud_surface = publishCloud(&pubSurfacePoints, surfaceCloud, cloudHeader.stamp, lidarFrame);
        pubLaserCloudInfo.publish(cloudInfo);
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "lio_sam");
    FeatureExtraction FE;
    ROS_INFO("\033[1;32m----> Feature Extraction Started.\033[0m");
    ros::spin();
    return 0;//test
}
