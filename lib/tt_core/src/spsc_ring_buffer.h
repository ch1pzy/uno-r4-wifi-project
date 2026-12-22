#pragma once

/**
 * @file spsc_ring_buffer.h
 * @brief Lock-free fixed-capacity single-producer single-consumer (SPSC) ring buffer.
 *
 * Designed for ISR-to-superloop communication on single-core Cortex-M4 targets
 * (and host native tests) with zero dynamic memory allocation.
 *
 * Usable slot count is `Capacity - 1` because one slot distinguishes full from
 * empty without requiring a separate atomic counter.
 */

#include <array>
#include <atomic>
#include <cstddef>
#include <type_traits>

namespace tt {

/**
 * @brief Fixed-size lock-free SPSC ring buffer storing trivially copyable items.
 *
 * Thread/ISR safety contract:
 * - Exactly ONE producer context may call `push()`.
 * - Exactly ONE consumer context may call `pop()` / `peek()`.
 * - `reset()` must only be called when both producer and consumer are quiescent
 *   (e.g., interrupts masked or during initialization).
 *
 * @tparam T Trivially copyable element type.
 * @tparam Capacity Power-of-two internal array length (>= 2). Usable capacity is `Capacity - 1`.
 */
template <typename T, std::size_t Capacity>
class SpscRingBuffer {
    static_assert(Capacity >= 2U, "SpscRingBuffer Capacity must be at least 2");
    static_assert((Capacity & (Capacity - 1U)) == 0U, "SpscRingBuffer Capacity must be a power of 2");
    static_assert(std::is_trivially_copyable_v<T>, "SpscRingBuffer element type must be trivially copyable");

  public:
    /** @brief Constructs an empty ring buffer. */
    constexpr SpscRingBuffer() noexcept = default;

    /**
     * @brief Pushes one item into the buffer (producer context only).
     *
     * @param item Element to copy into the next write slot.
     * @return True if enqueued; false if full (increments dropped counter).
     */
    [[nodiscard]] bool push(const T& item) noexcept {
        const std::size_t currentHead = head_.load(std::memory_order_relaxed);
        const std::size_t nextHead = (currentHead + 1U) & INDEX_MASK;
        if (nextHead == tail_.load(std::memory_order_acquire)) {
            droppedCount_.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }
        buffer_[currentHead] = item;
        head_.store(nextHead, std::memory_order_release);
        return true;
    }

    /**
     * @brief Pops the oldest item from the buffer (consumer context only).
     *
     * Uses an out-parameter rather than returning T by value to satisfy strict
     * `-Waggregate-return` embedded compiler flags.
     *
     * @param outItem Destination reference updated only when returning true.
     * @return True if an element was popped; false if buffer was empty.
     */
    [[nodiscard]] bool pop(T& outItem) noexcept {
        const std::size_t currentTail = tail_.load(std::memory_order_relaxed);
        if (currentTail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        outItem = buffer_[currentTail];
        tail_.store((currentTail + 1U) & INDEX_MASK, std::memory_order_release);
        return true;
    }

    /**
     * @brief Copies the oldest item without removing it (consumer context only).
     *
     * @param outItem Destination reference updated only when returning true.
     * @return True if an element is available; false if buffer is empty.
     */
    [[nodiscard]] bool peek(T& outItem) const noexcept {
        const std::size_t currentTail = tail_.load(std::memory_order_relaxed);
        if (currentTail == head_.load(std::memory_order_acquire)) {
            return false;
        }
        outItem = buffer_[currentTail];
        return true;
    }

    /**
     * @brief Returns the approximate number of queued elements.
     *
     * @return Count of unread items in `[0, Capacity - 1]`.
     */
    std::size_t getSize() const noexcept {
        const std::size_t currentHead = head_.load(std::memory_order_acquire);
        const std::size_t currentTail = tail_.load(std::memory_order_acquire);
        return (currentHead - currentTail) & INDEX_MASK;
    }

    /**
     * @brief Returns maximum number of simultaneously queued items (`Capacity - 1`).
     *
     * @return Usable capacity.
     */
    constexpr std::size_t getCapacity() const noexcept {
        return Capacity - 1U;
    }

    /**
     * @brief Returns true when no unread items are queued.
     *
     * @return True if empty.
     */
    bool isEmpty() const noexcept {
        return head_.load(std::memory_order_acquire) == tail_.load(std::memory_order_acquire);
    }

    /**
     * @brief Returns true when all `Capacity - 1` usable slots are occupied.
     *
     * @return True if full.
     */
    bool isFull() const noexcept {
        const std::size_t nextHead = (head_.load(std::memory_order_acquire) + 1U) & INDEX_MASK;
        return nextHead == tail_.load(std::memory_order_acquire);
    }

    /**
     * @brief Returns total count of items rejected due to buffer overflow.
     *
     * @return Cumulative dropped push count since construction or last `reset()`.
     */
    std::size_t getDroppedCount() const noexcept {
        return droppedCount_.load(std::memory_order_relaxed);
    }

    /**
     * @brief Clears all queued items and resets the dropped counter.
     *
     * Caller must ensure no concurrent `push()` or `pop()` executes during reset.
     */
    void reset() noexcept {
        head_.store(0U, std::memory_order_relaxed);
        tail_.store(0U, std::memory_order_relaxed);
        droppedCount_.store(0U, std::memory_order_relaxed);
    }

  private:
    static constexpr std::size_t INDEX_MASK = Capacity - 1U;

    std::array<T, Capacity> buffer_{};
    std::atomic<std::size_t> head_{0U};
    std::atomic<std::size_t> tail_{0U};
    std::atomic<std::size_t> droppedCount_{0U};
};

} // namespace tt
