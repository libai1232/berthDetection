#pragma once

#include <atomic>
#include <cmath>
#include <deque>
#include <mutex>
#include <thread>

#include "BridgeSimulatorAPI.h"
#include "CommunicationManager.h"
#include "SyncedLidarTypes.h"
#include "common_types.h"
#include "threadsafequeue.h"

namespace usv {

// Uses the time-synchronized 5-lidar package from topic_lidar_synced_5.
class BridgeDetectionNodeSynced {
private:
    using ProcessBridgeHoleFunc = std::function<void(
        double,             // timestamp
        C_LidarPoint**,     // 5 lidar point arrays
        int*,               // 5 lidar point counts
        int,                // lidar count (5)
        unsigned char*,     // image bytes
        int, int,           // w, h
        C_BridgeHoleResult* // out
    )>;

    std::shared_ptr<usv_framework::Channel<BridgeMeasureResult>> pub_result_;

    std::mutex mtx_;
    std::deque<SyncedLidar5PackagePtr> lidar_sync_buf_;
    const double max_time_diff_ = 0.05;
    const size_t max_buf_size_ = 50;

    usv_framework::ThreadSafeQueue<ImageFramePtr> image_queue_{5};

    std::thread worker_thread_;
    std::atomic<bool> is_running_{false};

    ProcessBridgeHoleFunc process_func_;

public:
    BridgeDetectionNodeSynced() = default;
    ~BridgeDetectionNodeSynced() { stop(); }

    void setProcessFunc(ProcessBridgeHoleFunc func) { process_func_ = func; }

    void init() {
        is_running_ = true;
        auto& comm = usv_framework::CommunicationManager::instance();

        comm.getChannel<SyncedLidar5Package>("topic_lidar_synced_5")->subscribe(
            [this](SyncedLidar5PackagePtr msg) { onSyncedLidars(msg); });

        comm.getChannel<ImageFrame>("topic_image")->subscribe(
            [this](ImageFramePtr msg) { image_queue_.push(msg); });

        pub_result_ = comm.getChannel<BridgeMeasureResult>("topic_bridge_result");

        worker_thread_ = std::thread(&BridgeDetectionNodeSynced::processLoop, this);
    }

    void stop() {
        if (!is_running_) return;
        is_running_ = false;
        image_queue_.shutdown();
        if (worker_thread_.joinable()) worker_thread_.join();
    }

private:
    void onSyncedLidars(SyncedLidar5PackagePtr msg) {
        if (!msg) return;
        std::lock_guard<std::mutex> lock(mtx_);
        lidar_sync_buf_.push_back(msg);
        while (lidar_sync_buf_.size() > max_buf_size_) {
            lidar_sync_buf_.pop_front();
        }
    }

    SyncedLidar5PackagePtr findBestSynced(double t) {
        SyncedLidar5PackagePtr best = nullptr;
        double best_diff = max_time_diff_;
        for (const auto& pkg : lidar_sync_buf_) {
            if (!pkg) continue;
            const double diff = std::abs(pkg->timestamp - t);
            if (diff <= best_diff) {
                best_diff = diff;
                best = pkg;
            }
        }
        return best;
    }

    void processLoop() {
        while (is_running_) {
            ImageFramePtr task;
            if (!image_queue_.pop(task)) break;
            if (!task) continue;

            SyncedLidar5PackagePtr pkg;
            {
                std::lock_guard<std::mutex> lock(mtx_);
                pkg = findBestSynced(task->timestamp);
            }
            if (!pkg || !process_func_) continue;

            C_LidarPoint* lidar_ptrs[5] = {nullptr};
            int lidar_counts[5] = {0};

            for (int i = 0; i < 5; ++i) {
                const auto& lf = pkg->lidars[i];
                if (lf && lf->point_count > 0 && !lf->points.empty()) {
                    lidar_ptrs[i] = (C_LidarPoint*)lf->points.data();
                    lidar_counts[i] = static_cast<int>(lf->point_count);
                }
            }

            C_BridgeHoleResult res{};
            process_func_(task->timestamp, lidar_ptrs, lidar_counts, 5,
                          task->image.data, task->image.cols, task->image.rows, &res);

            auto msg = std::make_shared<BridgeMeasureResult>();
            msg->timestamp = task->timestamp;
            msg->is_detected = res.is_detected;
            msg->average_center_3d = Eigen::Vector3d(res.x, res.y, res.z);
            pub_result_->publish(msg);
        }
    }
};

} // namespace usv

