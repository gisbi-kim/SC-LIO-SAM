#include "utility.h"
#include "lio_sam/cloud_info.h"

#include "voxel_vote_dynamic_filter.h"


struct smoothness_t{ 
    float value;
    size_t ind;
};

struct by_value{ 
    bool operator()(smoothness_t const &left, smoothness_t const &right) { 
        return left.value < right.value;
    }
};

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

    std::vector<smoothness_t> cloudSmoothness;
    float *cloudCurvature;
    int *cloudNeighborPicked;
    int *cloudLabel;

    sc_lio_sam_ext::VoxelVoteDynamicFilter voteDyn;

    // --- PCA feature metrics ---
    float *cloudLinearity;          // 角点指标：越大越像线
    int pcaK;                       // kNN 邻域大小
    float edgeLinearityTh;          // 角点阈值
    float surfCurvTh;               // 面点阈值




    FeatureExtraction()
    {
        subLaserCloudInfo = nh.subscribe<lio_sam::cloud_info>("lio_sam/deskew/cloud_info", 1, &FeatureExtraction::laserCloudInfoHandler, this, ros::TransportHints().tcpNoDelay());

        pubLaserCloudInfo = nh.advertise<lio_sam::cloud_info> ("lio_sam/feature/cloud_info", 1);
        pubCornerPoints = nh.advertise<sensor_msgs::PointCloud2>("lio_sam/feature/cloud_corner", 1);
        pubSurfacePoints = nh.advertise<sensor_msgs::PointCloud2>("lio_sam/feature/cloud_surface", 1);
        
        // Optional: dynamic object filtering (scan-to-scan time consistency)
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

        nh.param<int>  ("lio_sam/feature/pca_k", pcaK, 15);
        nh.param<float>("lio_sam/feature/edge_linearity_th", edgeLinearityTh, 0.85f);
        nh.param<float>("lio_sam/feature/surf_curv_th", surfCurvTh, 0.03f);

        ROS_WARN_STREAM("[PCAFeature] k=" << pcaK
            << " edge_linearity_th=" << edgeLinearityTh
            << " surf_curv_th=" << surfCurvTh);


        initializationValue();
    }

    void initializationValue()
    {
        cloudSmoothness.resize(N_SCAN*Horizon_SCAN);
        //jia
        cloudLinearity = new float[N_SCAN*Horizon_SCAN];


        downSizeFilter.setLeafSize(odometrySurfLeafSize, odometrySurfLeafSize, odometrySurfLeafSize);

        extractedCloud.reset(new pcl::PointCloud<PointType>());
        cornerCloud.reset(new pcl::PointCloud<PointType>());
        surfaceCloud.reset(new pcl::PointCloud<PointType>());

        cloudCurvature = new float[N_SCAN*Horizon_SCAN];
        cloudNeighborPicked = new int[N_SCAN*Horizon_SCAN];
        cloudLabel = new int[N_SCAN*Horizon_SCAN];
    }

    void laserCloudInfoHandler(const lio_sam::cloud_infoConstPtr& msgIn)
    {
        cloudInfo = *msgIn; // new cloud info
        cloudHeader = msgIn->header; // new cloud header
        pcl::fromROSMsg(msgIn->cloud_deskewed, *extractedCloud); // new cloud for extraction

        calculateSmoothness();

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

    // void calculateSmoothness()
    // {
    //     int cloudSize = extractedCloud->points.size();
    //     for (int i = 5; i < cloudSize - 5; i++)
    //     {
    //         float diffRange = cloudInfo.pointRange[i-5] + cloudInfo.pointRange[i-4]
    //                         + cloudInfo.pointRange[i-3] + cloudInfo.pointRange[i-2]
    //                         + cloudInfo.pointRange[i-1] - cloudInfo.pointRange[i] * 10
    //                         + cloudInfo.pointRange[i+1] + cloudInfo.pointRange[i+2]
    //                         + cloudInfo.pointRange[i+3] + cloudInfo.pointRange[i+4]
    //                         + cloudInfo.pointRange[i+5];            

    //         cloudCurvature[i] = diffRange*diffRange;//diffX * diffX + diffY * diffY + diffZ * diffZ;

    //         cloudNeighborPicked[i] = 0;
    //         cloudLabel[i] = 0;
    //         // cloudSmoothness for sorting
    //         cloudSmoothness[i].value = cloudCurvature[i];
    //         cloudSmoothness[i].ind = i;
    //     }
    // }

    void calculateSmoothness()
{
    const int cloudSize = (int)extractedCloud->size();
    if (cloudSize <= 0) return;

    pcl::KdTreeFLANN<PointType> kdtree;
    kdtree.setInputCloud(extractedCloud);

    const int k = std::max(5, pcaK);
    std::vector<int> idx(k);
    std::vector<float> dist2(k);

    // 先清空（只处理有效范围）
    for (int i = 0; i < cloudSize; ++i) {
        cloudCurvature[i] = 0.0f;
        cloudLinearity[i] = 0.0f;
        cloudNeighborPicked[i] = 0;
        cloudLabel[i] = 0;

        cloudSmoothness[i].value = 0.0f;
        cloudSmoothness[i].ind = i;
    }

    for (int i = 0; i < cloudSize; ++i)
    {
        // 可选：远距离不算（远处邻域稀疏，稳定性差）
        // if (cloudInfo.pointRange[i] > 80.0f) continue;

        if (kdtree.nearestKSearch(extractedCloud->points[i], k, idx, dist2) < k) {
            continue;
        }

        // 均值
        Eigen::Vector3f mu(0,0,0);
        for (int j = 0; j < k; ++j) {
            const auto &p = extractedCloud->points[idx[j]];
            mu += Eigen::Vector3f(p.x, p.y, p.z);
        }
        mu /= float(k);

        // 协方差
        Eigen::Matrix3f cov = Eigen::Matrix3f::Zero();
        for (int j = 0; j < k; ++j) {
            const auto &p = extractedCloud->points[idx[j]];
            Eigen::Vector3f d(p.x, p.y, p.z);
            d -= mu;
            cov += d * d.transpose();
        }
        cov /= float(k);

        // 特征值 λ0<=λ1<=λ2
        Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> es(cov);
        Eigen::Vector3f eval = es.eigenvalues();

        float l0 = std::max(eval(0), 1e-9f);
        float l1 = std::max(eval(1), 1e-9f);
        float l2 = std::max(eval(2), 1e-9f);

        // 面点指标：越小越平
        float curvature = l0 / (l0 + l1 + l2);

        // 角点指标：越大越像线
        float linearity = (l2 - l1) / l2;

        cloudCurvature[i] = curvature;
        cloudLinearity[i] = linearity;

        // cloudSmoothness 不再代表“曲率”，这里先放一个默认值，后面你用新的排序方式
        cloudSmoothness[i].value = curvature;
        cloudSmoothness[i].ind = i;
    }
}


    void markOccludedPoints()
    {
        int cloudSize = extractedCloud->points.size();
        // mark occluded points and parallel beam points
        for (int i = 5; i < cloudSize - 6; ++i)
        {
            // occluded points
            float depth1 = cloudInfo.pointRange[i];
            float depth2 = cloudInfo.pointRange[i+1];
            int columnDiff = std::abs(int(cloudInfo.pointColInd[i+1] - cloudInfo.pointColInd[i]));

            if (columnDiff < 10){
                // 10 pixel diff in range image
                if (depth1 - depth2 > 0.3){
                    cloudNeighborPicked[i - 5] = 1;
                    cloudNeighborPicked[i - 4] = 1;
                    cloudNeighborPicked[i - 3] = 1;
                    cloudNeighborPicked[i - 2] = 1;
                    cloudNeighborPicked[i - 1] = 1;
                    cloudNeighborPicked[i] = 1;
                }else if (depth2 - depth1 > 0.3){
                    cloudNeighborPicked[i + 1] = 1;
                    cloudNeighborPicked[i + 2] = 1;
                    cloudNeighborPicked[i + 3] = 1;
                    cloudNeighborPicked[i + 4] = 1;
                    cloudNeighborPicked[i + 5] = 1;
                    cloudNeighborPicked[i + 6] = 1;
                }
            }
            // parallel beam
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

                if (sp >= ep)
                    continue;



// 构造当前段的索引列表/
std::vector<int> segIdx;
segIdx.reserve(ep - sp + 1);
for (int k = sp; k <= ep; ++k) segIdx.push_back(k);

// ------------- 选角点：linearity 大的优先 -------------
std::sort(segIdx.begin(), segIdx.end(),
          [&](int a, int b){ return cloudLinearity[a] > cloudLinearity[b]; });

int largestPickedNum = 0;
for (int kk = 0; kk < (int)segIdx.size(); ++kk)
{
    int ind = segIdx[kk];
    if (cloudNeighborPicked[ind] == 0 && cloudLinearity[ind] > edgeLinearityTh)
    {
        largestPickedNum++;
        if (largestPickedNum <= 20) {
            cloudLabel[ind] = 1;
            cornerCloud->push_back(extractedCloud->points[ind]);
        } else {
            break;
        }

        cloudNeighborPicked[ind] = 1;

        // mark neighbors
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

// ------------- 选面点：curvature 小的优先 -------------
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


                for (int k = sp; k <= ep; k++)
                {
                    if (cloudLabel[k] <= 0){
                        surfaceCloudScan->push_back(extractedCloud->points[k]);
                    }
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
        // free cloud info memory
        freeCloudInfoMemory();
        // save newly extracted features
        cloudInfo.cloud_corner  = publishCloud(&pubCornerPoints,  cornerCloud,  cloudHeader.stamp, lidarFrame);
        cloudInfo.cloud_surface = publishCloud(&pubSurfacePoints, surfaceCloud, cloudHeader.stamp, lidarFrame);
        // publish to mapOptimization
        pubLaserCloudInfo.publish(cloudInfo);
    }
};


int main(int argc, char** argv)
{
    ros::init(argc, argv, "lio_sam");

    FeatureExtraction FE;

    ROS_INFO("\033[1;32m----> Feature Extraction Started.\033[0m");
   
    ros::spin();

    return 0;
}