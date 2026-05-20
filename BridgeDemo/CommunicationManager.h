#pragma once
#pragma once
#include <iostream>
#include <string>
#include <unordered_map>
#include <vector>
#include <functional>
#include <memory>
#include <mutex>
#include <shared_mutex>

namespace usv_framework {

    // ============================================================================
    // 1. 通道基类 (接口隔离与类型擦除)
    // ============================================================================
    // 只有继承公共基类，不同类型的 Channel<T> 才能存入同一个 std::unordered_map 中
    class IChannel {
    public:
        virtual ~IChannel() = default;
    };

    // ============================================================================
    // 2. 泛型通道实现类 (核心 Pub-Sub 逻辑)
    // ============================================================================
    template <typename T>
    class Channel : public IChannel {
    public:
        // 强制使用 shared_ptr<const T>，确保数据不可变，实现安全的“零拷贝”
        using MessagePtr = std::shared_ptr<const T>;
        using Callback = std::function<void(MessagePtr)>;

        /**
         * @brief 注册订阅者回调函数
         */
        void subscribe(Callback cb) {
            std::lock_guard<std::mutex> lock(sub_mutex_);
            subscribers_.push_back(cb);
        }

        /**
         * @brief 发布消息给所有订阅者
         */
        void publish(MessagePtr msg) {
            std::vector<Callback> callbacks_copy;

            {
                // 加锁拷贝回调函数列表，而不是在加锁状态下执行回调
                // 这是为了防止死锁 (例如回调函数内部又去订阅/发布其他 Topic)
                std::lock_guard<std::mutex> lock(sub_mutex_);
                callbacks_copy = subscribers_;
            }

            // 遍历执行回调函数 (这通常发生在发布者的线程中)
            for (const auto& cb : callbacks_copy) {
                if (cb) {
                    cb(msg);
                }
            }
        }

    private:
        std::vector<Callback> subscribers_;
        std::mutex sub_mutex_;
    };

    // ============================================================================
    // 3. 通信管理器 (全局单例数据总线)
    // ============================================================================
    class CommunicationManager {
    public:
        // 获取单例实例 (C++11 线程安全的局部静态变量)
        static CommunicationManager& instance() {
            static CommunicationManager inst;
            return inst;
        }

        /**
         * @brief 获取指定话题的通道 (如果不存在则自动创建)
         * @tparam T 消息的数据类型
         * @param topic_name 话题名称 (如 "topic_lidar")
         * @return std::shared_ptr<Channel<T>> 通道智能指针
         */
        template <typename T>
        std::shared_ptr<Channel<T>> getChannel(const std::string& topic_name) {
            // 使用读写锁 (C++17 shared_mutex) 优化高频访问
            // 读锁：检查 Topic 是否存在
            {
                std::unique_lock<std::mutex> read_lock(map_mutex_);
                auto it = channels_.find(topic_name);
                if (it != channels_.end()) {
                    // 将基类指针安全地向下转型为具体类型的通道
                    return std::dynamic_pointer_cast<Channel<T>>(it->second);
                }
            }

            // 写锁：如果 Topic 不存在，则创建新通道
            {
                std::unique_lock<std::mutex> write_lock(map_mutex_);
                // 双重检查锁定 (Double-Checked Locking)，防止多个线程同时要求创建同一个 Topic
                auto it = channels_.find(topic_name);
                if (it != channels_.end()) {
                    return std::dynamic_pointer_cast<Channel<T>>(it->second);
                }

                auto new_channel = std::make_shared<Channel<T>>();
                channels_[topic_name] = new_channel;
                return new_channel;
            }
        }

        /**
         * @brief 启动通信系统 (预留给可能涉及网络分发的情况)
         */
        void start() {
            std::cout << "[CommManager] Started locally." << std::endl;
        }

        /**
         * @brief 关闭系统，清理所有通道
         */
        void stop() {
            std::unique_lock<std::mutex> write_lock(map_mutex_);
            channels_.clear();
            std::cout << "[CommManager] Stopped and cleared all channels." << std::endl;
        }

    private:
        // 私有化构造和析构，强制使用单例
        CommunicationManager() = default;
        ~CommunicationManager() = default;
        CommunicationManager(const CommunicationManager&) = delete;
        CommunicationManager& operator=(const CommunicationManager&) = delete;

        // 存储所有话题通道的字典。Key: 话题名, Value: 基类接口指针
        std::unordered_map<std::string, std::shared_ptr<IChannel>> channels_;

        // 保护字典的读写锁
        std::mutex map_mutex_;
    };

} // namespace usv_framework
