#include <atomic>
#include <cstdint>
#include <functional>
#include <iostream>
#include <string>
#include <thread>

#include "spsc_queue.h"

namespace {

bool Check(bool condition, const char* message)
{
    if (condition) return true;
    std::cerr << "check failed: " << message << '\n';
    return false;
}

}  // namespace

int main()
{
    using Queue = xr::SpscQueue<int, 4>;
    static_assert(alignof(Queue) >= Queue::kCacheLineSize,
                  "queue indexes must not share a cache line");
    static_assert(sizeof(Queue) % Queue::kCacheLineSize == 0,
                  "queue must end on a cache-line boundary");

    Queue queue;
    if (!Check(queue.Empty(), "new queue must be empty")) return 1;
    if (!Check(queue.ReadableCount() == 0, "new queue readable count must be zero")) return 1;
    if (!Check(queue.TryPush(1), "push 1")) return 1;
    if (!Check(queue.TryPush(2), "push 2")) return 1;
    if (!Check(queue.TryPush(3), "push 3")) return 1;
    if (!Check(queue.ReadableCount() == 3, "full queue readable count must equal capacity minus one")) return 1;
    if (!Check(!queue.TryPush(4), "full queue must reject push")) return 1;

    int value = 0;
    if (!Check(queue.TryPop(value) && value == 1, "FIFO pop 1")) return 1;
    if (!Check(queue.ReadableCount() == 2, "readable count after pop must decrement")) return 1;
    if (!Check(queue.TryPush(4), "push after pop")) return 1;
    if (!Check(queue.ReadableCount() == 3, "readable count after wrapped push must increment")) return 1;
    if (!Check(queue.TryPop(value) && value == 2, "FIFO pop 2")) return 1;
    if (!Check(queue.TryPop(value) && value == 3, "FIFO pop 3")) return 1;
    if (!Check(queue.TryPop(value) && value == 4, "FIFO pop 4")) return 1;
    if (!Check(!queue.TryPop(value), "empty queue must reject pop")) return 1;
    if (!Check(queue.ReadableCount() == 0, "drained queue readable count must be zero")) return 1;

    // 先推进生产者和消费者索引跨过环形边界，再验证差值掩码得到的可读数量。
    Queue wrapped_queue;
    for (int i = 0; i < 7; ++i)
    {
        if (!Check(wrapped_queue.TryPush(int{i}), "push before wrap")) return 1;
        if (!Check(wrapped_queue.TryPop(value) && value == i, "pop before wrap")) return 1;
    }
    if (!Check(wrapped_queue.TryPush(10) && wrapped_queue.TryPush(11) && wrapped_queue.TryPush(12),
               "push three values after wrap"))
        return 1;
    if (!Check(wrapped_queue.ReadableCount() == 3, "wrapped queue readable count must remain correct")) return 1;

    xr::SpscQueue<std::string, 4> string_queue;
    if (!Check(string_queue.TryPush(std::string("alpha")), "push string alpha")) return 1;
    if (!Check(string_queue.TryPush(std::string("beta")), "push string beta")) return 1;
    std::string text;
    if (!Check(string_queue.TryPop(text) && text == "alpha", "pop string alpha")) return 1;
    if (!Check(string_queue.TryPop(text) && text == "beta", "pop string beta")) return 1;
    if (!Check(string_queue.TryPush(std::string("gamma")), "push string gamma")) return 1;
    string_queue.Clear();
    if (!Check(string_queue.Empty(), "clear must empty queue")) return 1;

    xr::SpscQueue<std::function<int(int)>, 4> task_queue;
    if (!Check(task_queue.TryPush([](int value) { return value + 1; }), "push task")) return 1;
    std::function<int(int)> task;
    if (!Check(task_queue.TryPop(task) && task(41) == 42, "execute popped task")) return 1;

    constexpr std::uint32_t kMessageCount = 200000;
    xr::SpscQueue<std::uint32_t, 64> threaded_queue;
    std::atomic<bool> producer_done{false};
    std::thread producer([&] {
        for (std::uint32_t i = 0; i < kMessageCount; ++i)
        {
            while (!threaded_queue.TryPush(std::move(i))) std::this_thread::yield();
        }
        producer_done.store(true, std::memory_order_release);
    });

    std::uint32_t expected = 0;
    while (expected < kMessageCount)
    {
        std::uint32_t received = 0;
        if (!threaded_queue.TryPop(received))
        {
            std::this_thread::yield();
            continue;
        }
        if (!Check(received == expected, "multi-thread FIFO order")) return 1;
        ++expected;
    }
    producer.join();
    if (!Check(producer_done.load(std::memory_order_acquire), "producer must finish")) return 1;

    std::cout << "spsc_queue_test passed\n";
    return 0;
}
