#pragma once

#include <array>
#include <deque>
#include <mutex>

#include "CommunicationManager.h"
#include "SyncedLidarTypes.h"

namespace usv {

class MultiLidarSyncNode {
public:
    // max_time_diff_seconds: max allowed |t_i - t_ref| for a synced set.
    // min_required_lidars: publish when at least this many lidars are matched (including ref).
    explicit MultiLidarSyncNode(double max_time_diff_seconds = 0.05,
                                size_t max_buf_size = 30,
                                int ref_index = 0,
                                int min_required_lidars = 5)
        : max_time_diff_(max_time_diff_seconds),
          max_buf_size_(max_buf_size),
          ref_index_(ref_index),
          min_required_lidars_(min_required_lidars) {}

    void init() {
        auto& comm = usv_framework::CommunicationManager::instance();

        for (int i = 0; i < 5; ++i) {
            const std::string topic = "topic_lidar_" + std::to_string(i);
            comm.getChannel<LidarFrame>(topic)->subscribe([this, i](LidarFramePtr msg) { handleLidar(i, msg); });
        }

        pub_sync_ = comm.getChannel<SyncedLidar5Package>("topic_lidar_synced_5");
    }

private:
    void handleLidar(int index, LidarFramePtr msg) {
        if (!msg) return;
        std::lock_guard<std::mutex> lock(mtx_);
        buffers_[index].push_back(msg);
        trim(buffers_[index]);
        tryMatchLocked();
    }

    void trim(std::deque<LidarFramePtr>& buf) {
        while (buf.size() > max_buf_size_) {
            buf.pop_front();
        }
    }

    void tryMatchLocked() {
        auto& ref_buf = buffers_[ref_index_];
        // 统计/调试：如果长期匹配不到完整 5 路集合，UI 将没有数据可画。
        // 这里只做轻量计数，避免刷屏。
        static size_t s_publish_count = 0;
        static size_t s_try_count = 0;
        static size_t s_miss_empty[5] = {0, 0, 0, 0, 0};
        static size_t s_miss_diff[5] = {0, 0, 0, 0, 0};
        while (!ref_buf.empty()) {
            const double t_ref = ref_buf.front()->timestamp;
            ++s_try_count;

            std::array<LidarFramePtr, 5> best{};
            best[ref_index_] = ref_buf.front();
            int matched = 1;

            for (int i = 0; i < 5; ++i) {
                if (i == ref_index_) continue;
                auto& buf = buffers_[i];
                if (buf.empty()) { ++s_miss_empty[i]; continue; }

                // Find nearest frame to t_ref.
                size_t best_j = 0;
                double best_diff = max_time_diff_;
                bool found = false;

                for (size_t j = 0; j < buf.size(); ++j) {
                    const double diff = std::abs(buf[j]->timestamp - t_ref);
                    if (diff <= best_diff) {
                        best_diff = diff;
                        best_j = j;
                        found = true;
                    }
                }

                if (!found) { ++s_miss_diff[i]; continue; }
                best[i] = buf[best_j];
                ++matched;
            }

            if (matched < min_required_lidars_) {
                // 对于“部分同步”模式：如果当前参考帧凑不齐要求的路数，则优先等待可能落后的流（还没到 t_ref）。
                bool any_lagging = false;
                for (int i = 0; i < 5; ++i) {
                    if (i == ref_index_) continue;
                    auto& buf = buffers_[i];
                    if (!buf.empty() && buf.back()->timestamp < t_ref) {
                        any_lagging = true;
                        break;
                    }
                }
                if (any_lagging) return;

                // 否则丢掉这帧参考帧（太老，凑不齐）。
                ref_buf.pop_front();
                continue;
            }

            // Drop frames that are older than (t_ref - max_time_diff_) to keep buffers fresh.
            const double cutoff = t_ref - max_time_diff_;
            for (int i = 0; i < 5; ++i) {
                auto& buf = buffers_[i];
                while (!buf.empty() && buf.front()->timestamp < cutoff) {
                    buf.pop_front();
                }
            }

            auto pkg = std::make_shared<SyncedLidar5Package>();
            pkg->timestamp = t_ref;
            pkg->lidars = best;
            pub_sync_->publish(pkg);
            ++s_publish_count;

            if (s_publish_count == 1 || s_publish_count % 10 == 0) {
                qDebug() << "[MultiLidarSyncNode] publish#" << (qulonglong)s_publish_count
                         << "try#" << (qulonglong)s_try_count
                         << "ref_idx=" << ref_index_
                         << "matched=" << matched
                         << "min_required=" << min_required_lidars_
                         << "miss_empty="
                         << (qulonglong)s_miss_empty[0] << (qulonglong)s_miss_empty[1]
                         << (qulonglong)s_miss_empty[2] << (qulonglong)s_miss_empty[3]
                         << (qulonglong)s_miss_empty[4]
                         << "miss_diff="
                         << (qulonglong)s_miss_diff[0] << (qulonglong)s_miss_diff[1]
                         << (qulonglong)s_miss_diff[2] << (qulonglong)s_miss_diff[3]
                         << (qulonglong)s_miss_diff[4];
            }

            // Move on to next reference frame.
            ref_buf.pop_front();
        }
    }

private:
    std::array<std::deque<LidarFramePtr>, 5> buffers_{};
    std::mutex mtx_;
    std::shared_ptr<usv_framework::Channel<SyncedLidar5Package>> pub_sync_;

    double max_time_diff_ = 0.05;
    size_t max_buf_size_ = 30;
    int ref_index_ = 0;
    int min_required_lidars_ = 5;
};

} // namespace usv
