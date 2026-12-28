#pragma once

/**
 * @file spsc_queue.h
 * @brief 固定容量、单生产者单消费者的无锁环形队列。
 */

#include <array>
#include <atomic>
#include <cstddef>
#include <new>
#include <type_traits>
#include <utility>

namespace xr {

/**
 * @brief 固定容量的 SPSC 无锁队列。
 *
 * 队列只允许一个生产者线程调用 TryPush()，一个消费者线程调用 TryPop()。
 * 生产者索引和消费者索引分别按缓存行对齐，避免两个索引发生伪共享。
 *
 * @tparam T 队列元素类型，必须可无异常地移动构造和移动赋值。
 * @tparam Capacity 队列容量，必须是大于 1 的 2 的幂。
 */
template <typename T, std::size_t Capacity>
class SpscQueue
{
    static_assert(Capacity > 1, "SPSC queue capacity must be greater than one");
    static_assert((Capacity & (Capacity - 1)) == 0, "SPSC queue capacity must be a power of two");
    static_assert(std::is_nothrow_move_constructible_v<T>,
                  "SPSC queue element must be nothrow move constructible");
    static_assert(std::is_nothrow_move_assignable_v<T>,
                  "SPSC queue element must be nothrow move assignable");
    static_assert(std::atomic<std::size_t>::is_always_lock_free,
                  "SPSC queue requires lock-free size_t atomics");

   public:
    // 目标平台 x86_64/aarch64 的缓存行大小，用于隔离生产者索引和消费者索引。
    static constexpr std::size_t kCacheLineSize = 64;

    SpscQueue() = default;
    SpscQueue(const SpscQueue&) = delete;
    SpscQueue& operator=(const SpscQueue&) = delete;
    SpscQueue(SpscQueue&&) = delete;
    SpscQueue& operator=(SpscQueue&&) = delete;

    /**
     * @brief 销毁队列中尚未消费的元素。
     * @note 只能在生产者和消费者都停止后调用。
     */
    ~SpscQueue()
    {
        const std::size_t write_index = write_index_.load(std::memory_order_relaxed);
        std::size_t read_index = read_index_.load(std::memory_order_relaxed);
        while (read_index != write_index)
        {
            Slot(read_index)->~T();
            read_index = Increment(read_index);
        }
    }

    /**
     * @brief 由生产者线程尝试入队一个元素。
     * @param value 待入队元素，调用后处于有效但未指定状态。
     * @return 成功返回 true；队列已满返回 false。
     */
    [[nodiscard]] bool TryPush(T&& value) noexcept
    {
        const std::size_t write_index = write_index_.load(std::memory_order_relaxed);
        const std::size_t next_write_index = Increment(write_index);
        if (next_write_index == read_index_.load(std::memory_order_acquire)) return false;

        new (Slot(write_index)) T(std::move(value));
        write_index_.store(next_write_index, std::memory_order_release);
        return true;
    }

    /**
     * @brief 由消费者线程尝试出队一个元素。
     * @param out 输出元素；成功时被移动赋值。
     * @return 成功返回 true；队列为空返回 false。
     */
    [[nodiscard]] bool TryPop(T& out) noexcept
    {
        const std::size_t read_index = read_index_.load(std::memory_order_relaxed);
        if (read_index == write_index_.load(std::memory_order_acquire)) return false;

        T* value = Slot(read_index);
        out = std::move(*value);
        value->~T();
        read_index_.store(Increment(read_index), std::memory_order_release);
        return true;
    }

    /**
     * @brief 查询队列是否为空。
     * @note 多线程下只反映调用瞬间的状态。
     */
    [[nodiscard]] bool Empty() const noexcept
    {
        return read_index_.load(std::memory_order_acquire) ==
               write_index_.load(std::memory_order_acquire);
    }

    /**
     * @brief 查询当前队列中已可读元素数量的下界。
     * @return 消费者视角下至少可立即 TryPop() 的元素数量，范围 [0, Capacity - 1]。
     * @note 推荐仅在消费者线程调用。生产者并发入队时返回值可能小于实际数量，
     *       但保证至少有返回值个元素可以立即出队；无符号差值配合掩码可安全处理索引回绕。
     */
    [[nodiscard]] std::size_t ReadableCount() const noexcept
    {
        const std::size_t write_index = write_index_.load(std::memory_order_acquire);
        const std::size_t read_index = read_index_.load(std::memory_order_relaxed);
        return (write_index - read_index) & kMask;
    }

    /**
     * @brief 清空队列并销毁所有未消费元素。
     * @note 只能在生产者和消费者都停止后调用。
     */
    void Clear() noexcept
    {
        const std::size_t write_index = write_index_.load(std::memory_order_relaxed);
        std::size_t read_index = read_index_.load(std::memory_order_relaxed);
        while (read_index != write_index)
        {
            Slot(read_index)->~T();
            read_index = Increment(read_index);
        }
        read_index_.store(write_index, std::memory_order_release);
    }

   private:
    using Storage = std::aligned_storage_t<sizeof(T), alignof(T)>;

    static constexpr std::size_t kMask = Capacity - 1;

    static constexpr std::size_t Increment(std::size_t index) noexcept { return (index + 1) & kMask; }

    T* Slot(std::size_t index) noexcept { return std::launder(reinterpret_cast<T*>(&slots_[index])); }

    // 生产者写入位置，独占一个缓存行，避免与消费者索引伪共享。
    alignas(kCacheLineSize) std::atomic<std::size_t> write_index_{0};
    // 消费者读取位置，独占一个缓存行，避免与生产者索引伪共享。
    alignas(kCacheLineSize) std::atomic<std::size_t> read_index_{0};
    // 元素存储区，从下一个缓存行开始，避免与消费者索引共享缓存行。
    alignas(kCacheLineSize) std::array<Storage, Capacity> slots_{};
};

}  // namespace xr
