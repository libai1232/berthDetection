#pragma once
#include "common_types.h"
#include "CommunicationManager.h"
#include "threadsafequeue.h"
#include <thread>
#include <atomic>
#include <functional>
#include <mutex>
#include <map>
#include "BridgeSimulatorAPI.h"

namespace usv {

// ? 关键升级：函数包装器现在支持 5 个雷达的指针数组
using ProcessBridgeHoleFunc = std::function<void(
    double,             // 时间戳
    C_LidarPoint**,     // 5个点云数组的地址
    int*,               // 5个点云的数量数组
    int,                // 雷达总数 (5)
    unsigned char*,     // 图像数据
    int, int,           // 宽、高
    C_BridgeHoleResult* // 结果接回
)>;

class BridgeDetectionNode {
private:
    // 1. 通信相关
    std::shared_ptr<usv_framework::Channel<BridgeMeasureResult>> pub_result_;
    
    // 2. 核心缓冲区：存放 5 个雷达最新的点云包
    std::mutex buffer_mtx_;
    std::map<int, std::shared_ptr<const LidarFrame>> lidar_buffer_;
    
    // 3. 图像触发队列（以图像作为计算触发点）
    usv_framework::ThreadSafeQueue<ImageFramePtr> image_queue_{ 5 };
    
    // 4. 线程管理
    std::thread worker_thread_;
    std::atomic<bool> is_running_{ false };

    // 5. 挂载的算法函数地址
    ProcessBridgeHoleFunc process_func_; 

public:
    BridgeDetectionNode() = default;
    ~BridgeDetectionNode() { stop(); }

    void setProcessFunc(ProcessBridgeHoleFunc func) {
        process_func_ = func;
    }

    void init() {
        is_running_ = true;
        auto& comm = usv_framework::CommunicationManager::instance();

        // --- ? 重点 A：订阅 5 路雷达话题 ---
        for (int i = 0; i < 5; ++i) {
            std::string topic = "topic_lidar_" + std::to_string(i);
            comm.getChannel<LidarFrame>(topic)->subscribe([this, i](std::shared_ptr<const LidarFrame> msg) {
                std::lock_guard<std::mutex> lock(buffer_mtx_);
                lidar_buffer_[i] = msg; // 更新对应编号雷达的最新的包
            });
        }

        // --- ? 重点 B：订阅图像话题 (作为触发器) ---
        // 假设图像话题名为 "topic_image"
        auto sub_img = comm.getChannel<ImageFrame>("topic_image");
        sub_img->subscribe([this](ImageFramePtr msg) {
            image_queue_.push(msg);
        });

        // 准备发布检测结果的话题
        pub_result_ = comm.getChannel<BridgeMeasureResult>("topic_bridge_result");
        
        // 开启计算流水线线程
        worker_thread_ = std::thread(&BridgeDetectionNode::processLoop, this);
    }

    void stop() {
        if (is_running_) {
            is_running_ = false;
            image_queue_.shutdown();
            if (worker_thread_.joinable()) worker_thread_.join();
        }
    }

private:
	void processLoop() {
    while (is_running_) {
        // 1. 获取任务（这里暂时保持图像触发，或者你可以改用定时触发）
        ImageFramePtr task;
        if (image_queue_.pop(task)) { 
            if (!task) continue;

            C_LidarPoint* lidar_ptrs[5] = { nullptr };
            int lidar_counts[5] = { 0 };
            bool ready_to_go = false;

            {
                std::lock_guard<std::mutex> lock(buffer_mtx_);
                
                // ? 修正 1：不再强求 5 个雷达全齐，只要有数就干活
                if (!lidar_buffer_.empty()) { 
                    for (int i = 0; i < 5; ++i) {
                        // ? 修正 2：安全检查。先看看这个索引 i 的雷达有没有数据
                        if (lidar_buffer_.count(i) > 0 && lidar_buffer_[i] != nullptr) {
                            lidar_ptrs[i] = (C_LidarPoint*)lidar_buffer_[i]->points.data();
                            lidar_counts[i] = lidar_buffer_[i]->point_count;
                        } else {
                            // 如果这路雷达没数，指针设为空，数量设为 0
                            lidar_ptrs[i] = nullptr;
                            lidar_counts[i] = 0;
                        }
                    }
                    ready_to_go = true;
                }
            }

            if (ready_to_go && process_func_) {
                C_BridgeHoleResult res;
                // 这里我们调用算法
                process_func_(task->timestamp, lidar_ptrs, lidar_counts, 5, 
                              task->image.data, task->image.cols, task->image.rows, &res);
                
                // 发布结果给 UI
                auto msg = std::make_shared<BridgeMeasureResult>();
                msg->timestamp = task->timestamp;
                msg->is_detected = res.is_detected;
                msg->average_center_3d = Eigen::Vector3d(res.x, res.y, res.z);
                pub_result_->publish(msg);
            }
        }
    }
}
};

} // namespace usv
