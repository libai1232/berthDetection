#pragma once
#pragma once
#include <vector>
#include <memory>
#include <opencv2/opencv.hpp>
#include <Eigen/Dense>

namespace usv {

    struct LidarPoint {
        float x, y, z;
        float intensity;
    };

    struct LidarFrame {
        double timestamp; // 绝对时间戳 (秒)
        uint32_t point_count;
        std::vector<LidarPoint> points;
    };

    struct ImageFrame {
        double timestamp; // 绝对时间戳 (秒)
        cv::Mat image;
    };

    struct BridgeMeasureResult {
        double timestamp;
        bool is_detected;
        Eigen::Vector3d average_center_3d; // 落在图像内的 3D 点平均坐标
    };

    using LidarFramePtr = std::shared_ptr<const LidarFrame>;
    using ImageFramePtr = std::shared_ptr<const ImageFrame>;
    using BridgeResultPtr = std::shared_ptr<const BridgeMeasureResult>;

    struct SyncedSensorPackage {
        double timestamp;
        LidarFramePtr lidar;
        ImageFramePtr image;
    };

  


    using SyncedPackagePtr = std::shared_ptr<const SyncedSensorPackage>;



} // namespace usv
