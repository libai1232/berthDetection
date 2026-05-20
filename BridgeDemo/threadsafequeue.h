#pragma once

#include <queue>
#include <mutex>
#include <condition_variable>
#include <memory>
#include <atomic>
#include <iostream>

namespace usv_framework {

template <typename T>
class ThreadSafeQueue {
public:
    /**
     * @brief 构造函数
     * @param max_capacity 队列最大容量。0表示无界(危险)，建议设置如 5 或 10
     */
    explicit ThreadSafeQueue(size_t max_capacity = 0) 
        : max_capacity_(max_capacity), is_shutdown_(false), dropped_count_(0) {}

    ~ThreadSafeQueue() {
        shutdown();
    }

    // 禁用拷贝和赋值
    ThreadSafeQueue(const ThreadSafeQueue&) = delete;
    ThreadSafeQueue& operator=(const ThreadSafeQueue&) = delete;

    /**
     * @brief 生产者调用：放入数据，如果满则丢弃最老的数据
     * * 将数据推入队列，并通知一个正在等待的消费者
     */
    void push(T value) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (is_shutdown_) return;

        // 【核心修改】容量控制与丢弃策略
        if (max_capacity_ > 0 && queue_.size() >= max_capacity_) {
            queue_.pop(); // 弹出最老的数据
            dropped_count_++; // 记录丢包数
            
            // 注意：在实际工程中，这里可以触发一个报警回调，通知监控系统
            // 尽量不要在锁内直接 std::cout，避免拖慢生产者
        }

        queue_.push(std::move(value));
        cond_var_.notify_one();// 唤醒一个阻塞在 pop() 上的线程
    }
    /**
     * @brief 消费者调用 (阻塞式)：弹出数据。如果队列为空，则线程休眠等待
     * @param value 用于接收弹出的数据
     * @return true 表示成功获取数据；false 表示队列已关闭且为空
     */

    bool pop(T& value) {
        std::unique_lock<std::mutex> lock(mutex_);
        cond_var_.wait(lock, [this] { return !queue_.empty() || is_shutdown_; });

        // 如果被唤醒后发现队列是空的，且已经被关闭，说明程序准备退出了
        if (queue_.empty() && is_shutdown_) return false;

        value = std::move(queue_.front());
        queue_.pop();
        return true;
    }

    /**
     * @brief 消费者调用 (非阻塞式)：尝试弹出数据。如果不为空立即返回，否则不等待直接返回
     * @param value 用于接收弹出的数据
     * @return true 获取成功；false 队列为空
     */

    bool try_pop(T& value) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (queue_.empty()) return false;
        value = std::move(queue_.front());
        queue_.pop();
        return true;
    }


    /**
     * @brief 获取当前队列大小
     */

    size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return queue_.size();
    }

    // 获取并重置丢包计数器（供监控线程读取）
    size_t get_and_reset_dropped_count() {
        return dropped_count_.exchange(0);
    }

    /**
         * @brief 关闭队列
         * @note 极其重要！在系统退出时调用，它会唤醒所有因为调用 pop() 而死锁挂起的线程，让它们安全退出
         */

    void shutdown() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            is_shutdown_ = true;
        }
        cond_var_.notify_all();
    }

private:
    std::queue<T> queue_;
    size_t max_capacity_;                // 最大容量
    mutable std::mutex mutex_;
    std::condition_variable cond_var_;
    bool is_shutdown_;
    std::atomic<size_t> dropped_count_; // 丢包统计
};

} // namespace usv_framework