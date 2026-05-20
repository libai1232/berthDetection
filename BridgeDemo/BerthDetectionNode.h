#pragma once
#include "common_types.h"
#include "CommunicationManager.h"
#include "BridgeSimulatorAPI.h" // 务必包含你的 DLL 导出 API 头文件
#include "ThreadSafeQueue.h"
#include "SyncedLidarTypes.h"
#include "LidarExtrinsics210.h"
#include <thread>
#include <atomic>
#include <vector>
#include <functional>
#include <memory>
#include <cmath>
#include <algorithm>

// ========================================================
// 🌟 修复 1：在这里显式定义 DLL 泊位检测的函数指针类型
// ========================================================
typedef void (*ProcessBerthFuncDll)(const C_LidarPoint*, int, C_BerthResult*);

namespace usv {

    class BerthDetectionNode {
    private:
        // 保存从 DLL 加载进来的函数指针
        ProcessBerthFuncDll m_processFunc = nullptr;

        // 🌟 修复 2：队列的数据类型必须加上 const，匹配底层通讯框架的严格要求
        usv_framework::ThreadSafeQueue<SyncedLidar5PackagePtr> sync_queue_{ 1 };

        std::thread worker_thread_;
        std::atomic<bool> is_running_{ false };

        // 用于将 DLL 计算结果回传给 MainWindow 的回调函数
        using ResultCallback = std::function<void(bool, float, float, float, float, float)>;
        ResultCallback m_resultCallback = nullptr;

        C_BerthResult last_stable_result_{};
        int stable_hit_count_ = 0;
        int stable_miss_count_ = 0;
        bool has_stable_result_ = false;

        static constexpr int kMinStableHits = 3;
        static constexpr int kMaxStableMisses = 3;
        static constexpr float kSmoothAlpha = 0.35f;
        static constexpr float kMaxAbsCoordinateMeters = 300.0f;
        static constexpr float kMaxAbsHeightMeters = 100.0f;
        static constexpr float kMaxResultCoordinateMeters = 120.0f;
        static constexpr float kMinBerthLengthMeters = 3.0f;
        static constexpr float kMaxBerthLengthMeters = 80.0f;
        static constexpr float kMinBerthWidthMeters = 1.5f;
        static constexpr float kMaxBerthWidthMeters = 50.0f;
        static constexpr float kMinBerthAreaSquareMeters = 8.0f;
        static constexpr float kMaxStableCenterJumpMeters = 10.0f;
        static constexpr float kSupportMarginMeters = 3.0f;
        static constexpr int kMinNearbySupportPoints = 20;

    public:
        BerthDetectionNode() = default;
        ~BerthDetectionNode() { stop(); }

        // 绑定 DLL 函数指针
        void setProcessFunc(ProcessBerthFuncDll func) { m_processFunc = func; }

        // 绑定界面更新回调
        void setResultCallback(ResultCallback cb) { m_resultCallback = cb; }

        void init() {
            is_running_ = true;
            auto& comm = usv_framework::CommunicationManager::instance();

            // 订阅 Qt 界面发出的 0 号雷达数据
            auto sub_lidar = comm.getChannel<SyncedLidar5Package>("topic_lidar_synced_5");

            // 🌟 修复 3：lambda 表达式的参数加上 const
            sub_lidar->subscribe([this](SyncedLidar5PackagePtr msg) {
                sync_queue_.push(msg);
            });

            // 启动后台处理线程
            worker_thread_ = std::thread(&BerthDetectionNode::processLoop, this);
        }

        void stop() {
            if (is_running_) {
                is_running_ = false;
                sync_queue_.shutdown();
                if (worker_thread_.joinable()) {
                    worker_thread_.join();
                }
            }
        }

    private:
        void processLoop() {
            // 🌟 修复 4：这里取出的指针也要带 const
            SyncedLidar5PackagePtr pkg;

            while (is_running_) {
                if (sync_queue_.pop(pkg)) {
                    if (!pkg || !m_processFunc) continue;

                    // 1. 将 LidarFrame 转换为 DLL 需要的 C_LidarPoint 数组
                    std::vector<C_LidarPoint> c_points;
                    for (int i = 0; i < 5; ++i) {
                        const auto& lf = pkg->lidars[i];
                        if (!lf) continue;
                        const auto T = LidarExtrinsics210::T_Lidar_To_210(i);
                        for (const auto& pt : lf->points) {
                            if (!isUsablePoint(pt)) continue;
                            Eigen::Vector4d p(pt.x, pt.y, pt.z, 1.0);
                            Eigen::Vector4d q = T * p;
                            c_points.push_back({ (float)q.x(), (float)q.y(), (float)q.z(), pt.intensity });
                        }
                    }

                    if (c_points.empty()) {
                        publishResult(stabilizeResult(C_BerthResult{}, c_points));
                        continue;
                    }

                    // 2. 准备接收 DLL 结果的结构体
                    C_BerthResult result{};

                    // 3. 调用 DLL 算法！
                    m_processFunc(c_points.data(), c_points.size(), &result);

                    // 4. 如果检测到泊位，通过回调传回主界面
                    publishResult(stabilizeResult(result, c_points));
                }
            }
        }

        bool isUsablePoint(const LidarPoint& pt) const {
            return std::isfinite(pt.x) &&
                   std::isfinite(pt.y) &&
                   std::isfinite(pt.z) &&
                   std::isfinite(pt.intensity) &&
                   std::fabs(pt.x) <= kMaxAbsCoordinateMeters &&
                   std::fabs(pt.y) <= kMaxAbsCoordinateMeters &&
                   std::fabs(pt.z) <= kMaxAbsHeightMeters;
        }

        static bool isUsableResult(const C_BerthResult& result) {
            return result.is_detected &&
                   std::isfinite(result.cx) &&
                   std::isfinite(result.cy) &&
                   std::isfinite(result.l) &&
                   std::isfinite(result.w) &&
                   std::isfinite(result.angle) &&
                   std::fabs(result.cx) <= kMaxResultCoordinateMeters &&
                   std::fabs(result.cy) <= kMaxResultCoordinateMeters &&
                   result.l >= kMinBerthLengthMeters &&
                   result.l <= kMaxBerthLengthMeters &&
                   result.w >= kMinBerthWidthMeters &&
                   result.w <= kMaxBerthWidthMeters &&
                   result.l * result.w >= kMinBerthAreaSquareMeters;
        }

        C_BerthResult stabilizeResult(const C_BerthResult& raw_result,
                                      const std::vector<C_LidarPoint>& points) {
            C_BerthResult output{};
            C_BerthResult candidate = raw_result;
            candidate.angle = normalizeAngle(candidate.angle);

            if (isUsableResult(candidate) &&
                hasNearbyPointSupport(candidate, points) &&
                !isStableJump(candidate)) {
                stable_miss_count_ = 0;
                ++stable_hit_count_;

                if (!has_stable_result_ && stable_hit_count_ == 1) {
                    last_stable_result_ = candidate;
                } else {
                    smoothIntoLastResult(candidate);
                }

                if (stable_hit_count_ >= kMinStableHits) {
                    has_stable_result_ = true;
                }

                if (has_stable_result_) {
                    output = last_stable_result_;
                    output.is_detected = true;
                }
                return output;
            }

            stable_hit_count_ = 0;
            ++stable_miss_count_;

            if (has_stable_result_ && stable_miss_count_ <= kMaxStableMisses) {
                output = last_stable_result_;
                output.is_detected = true;
                return output;
            }

            has_stable_result_ = false;
            last_stable_result_ = C_BerthResult{};
            return output;
        }

        void smoothIntoLastResult(const C_BerthResult& raw_result) {
            last_stable_result_.is_detected = true;
            last_stable_result_.cx = smooth(last_stable_result_.cx, raw_result.cx);
            last_stable_result_.cy = smooth(last_stable_result_.cy, raw_result.cy);
            last_stable_result_.l = smooth(last_stable_result_.l, raw_result.l);
            last_stable_result_.w = smooth(last_stable_result_.w, raw_result.w);
            last_stable_result_.angle = smoothAngle(last_stable_result_.angle, raw_result.angle);
        }

        static float smooth(float previous, float current) {
            return previous * (1.0f - kSmoothAlpha) + current * kSmoothAlpha;
        }

        static float smoothAngle(float previous, float current) {
            float delta = current - previous;
            if (delta > 180.0f) {
                delta -= 360.0f;
            } else if (delta < -180.0f) {
                delta += 360.0f;
            }
            return previous + delta * kSmoothAlpha;
        }

        static float normalizeAngle(float angle) {
            while (angle > 180.0f) {
                angle -= 360.0f;
            }
            while (angle < -180.0f) {
                angle += 360.0f;
            }
            return angle;
        }

        bool isStableJump(const C_BerthResult& result) const {
            if (!has_stable_result_) {
                return false;
            }

            const float dx = result.cx - last_stable_result_.cx;
            const float dy = result.cy - last_stable_result_.cy;
            return (dx * dx + dy * dy) >
                   (kMaxStableCenterJumpMeters * kMaxStableCenterJumpMeters);
        }

        bool hasNearbyPointSupport(const C_BerthResult& result,
                                   const std::vector<C_LidarPoint>& points) const {
            const float support_radius =
                0.5f * std::max(result.l, result.w) + kSupportMarginMeters;
            const float support_radius2 = support_radius * support_radius;

            int nearby_count = 0;
            for (const auto& pt : points) {
                const float dx = pt.x - result.cx;
                const float dy = pt.y - result.cy;
                if (dx * dx + dy * dy <= support_radius2) {
                    ++nearby_count;
                    if (nearby_count >= kMinNearbySupportPoints) {
                        return true;
                    }
                }
            }

            return false;
        }

        void publishResult(const C_BerthResult& result) {
            if (m_resultCallback) {
                m_resultCallback(result.is_detected,
                                 result.cx,
                                 result.cy,
                                 result.l,
                                 result.w,
                                 result.angle);
            }
        }
    };

} // namespace usv
