#pragma once
#pragma once
#include "common_types.h"
#include "CommunicationManager.h"
#include <deque>
#include <mutex>

namespace usv {

    class SensorSyncNode {
    private:
        std::deque<LidarFramePtr> lidar_buffer_;
        std::deque<ImageFramePtr> image_buffer_;
        std::mutex mtx_;

        std::shared_ptr<usv_framework::Channel<SyncedSensorPackage>> pub_sync_;

        const double MAX_TIME_DIFF = 0.5; // 50ms 容忍度
        const size_t MAX_BUF_SIZE = 10;

    public:
        void init() {
            auto& comm = usv_framework::CommunicationManager::instance();

            // 1. 订阅原始数据
            comm.getChannel<LidarFrame>("topic_lidar")->subscribe(
                [this](LidarFramePtr msg) { handleLidar(msg); });

            comm.getChannel<ImageFrame>("topic_camera")->subscribe(
                [this](ImageFramePtr msg) { handleImage(msg); });

            // 2. 准备发布同步包
            pub_sync_ = comm.getChannel<SyncedSensorPackage>("topic_synced_sensors");
        }

    private:
        void handleLidar(LidarFramePtr msg) {
            std::lock_guard<std::mutex> lock(mtx_);
            lidar_buffer_.push_back(msg);
            if (lidar_buffer_.size() > MAX_BUF_SIZE) lidar_buffer_.pop_front();
            tryMatch();
           
        }

        void handleImage(ImageFramePtr msg) {
            std::lock_guard<std::mutex> lock(mtx_);
            image_buffer_.push_back(msg);
            if (image_buffer_.size() > MAX_BUF_SIZE) image_buffer_.pop_front();
            tryMatch();
        }

        void tryMatch() {
            // 简单的对齐策略：以雷达为基准寻找最近的图像


            while (!lidar_buffer_.empty()) {
                double target_time = lidar_buffer_.front()->timestamp;
                ImageFramePtr best_img = nullptr;
                double min_diff = MAX_TIME_DIFF;

                for (auto it = image_buffer_.begin(); it != image_buffer_.end(); ) {
                    double diff = std::abs((*it)->timestamp - target_time);

                    if (diff < min_diff) {
                        min_diff = diff;
                        best_img = *it;
                    }

                    // 清理过时图像
                    if ((*it)->timestamp < target_time - 0.1) it = image_buffer_.erase(it);
                    else ++it;
                }

                if (best_img) {
                    // 找到匹配，封装发布
                    auto pkg = std::make_shared<SyncedSensorPackage>();
                    pkg->timestamp = target_time;
                    pkg->lidar = lidar_buffer_.front();
                    pkg->image = best_img;
                    pub_sync_->publish(pkg);

                    lidar_buffer_.pop_front(); // 处理完毕，弹出
                }
                else {
                    // 如果图像库中最新的还没到雷达时间，等待更多数据
                    if (!image_buffer_.empty() && image_buffer_.back()->timestamp < target_time) break;
                    // 如果库里有数据但没配上（误差太大），丢弃该雷达帧
                    if (image_buffer_.size() >= MAX_BUF_SIZE) lidar_buffer_.pop_front();
                    break;
                }
                printf("Match found at t=%.3f\n", target_time);
            }
            
        }
    };
}