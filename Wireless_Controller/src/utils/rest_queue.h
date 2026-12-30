#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

// Fixed-capacity FIFO of fixed-size packets. Not thread-safe: the caller holds the REST mutex.
template <size_t CAPACITY, size_t PACKET_SIZE>
class RestPacketRing
{
public:
    void clear() { head_ = tail_ = count_ = 0; }

    bool pushBack(const void *packet)
    {
        if (count_ >= CAPACITY)
            return false;
        memcpy(slots_[tail_], packet, PACKET_SIZE);
        tail_ = (tail_ + 1) % CAPACITY;
        count_++;
        return true;
    }

    // Reinsert at the head, e.g. after a failed write so packet order is preserved.
    bool pushFront(const void *packet)
    {
        if (count_ >= CAPACITY)
            return false;
        head_ = (head_ + CAPACITY - 1) % CAPACITY;
        memcpy(slots_[head_], packet, PACKET_SIZE);
        count_++;
        return true;
    }

    bool popFront(void *packet)
    {
        if (count_ == 0)
            return false;
        memcpy(packet, slots_[head_], PACKET_SIZE);
        head_ = (head_ + 1) % CAPACITY;
        count_--;
        return true;
    }

    size_t size() const { return count_; }

private:
    uint8_t slots_[CAPACITY][PACKET_SIZE];
    size_t head_ = 0;
    size_t tail_ = 0;
    size_t count_ = 0;
};
