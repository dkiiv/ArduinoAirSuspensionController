// Host test for the REST packet FIFO ring (P2-15).
#include "../src/utils/rest_queue.h"

#include <cassert>
#include <cstdio>
#include <cstring>

static void put(RestPacketRing<3, 4> &q, uint32_t v) { assert(q.pushBack(&v)); }
static uint32_t get(RestPacketRing<3, 4> &q)
{
    uint32_t v = 0;
    assert(q.popFront(&v));
    return v;
}

int main()
{
    RestPacketRing<3, 4> q;

    // FIFO order and wrap-around at capacity 3.
    put(q, 1);
    put(q, 2);
    put(q, 3);
    const uint32_t four = 4;
    assert(!q.pushBack(&four)); // full: new packet is dropped, queue unchanged
    assert(q.size() == 3);
    assert(get(q) == 1);
    assert(get(q) == 2);
    assert(get(q) == 3);
    uint32_t empty = 0;
    assert(!q.popFront(&empty));

    // A failed write requeued at the front stays in order.
    put(q, 10);
    put(q, 20);
    uint32_t first = get(q);
    assert(first == 10);
    uint32_t retry = 10;
    assert(q.pushFront(&retry));
    assert(get(q) == 10);
    assert(get(q) == 20);
    assert(q.size() == 0);

    // pushFront with the ring wrapped.
    put(q, 1);
    put(q, 2);
    assert(get(q) == 1);
    put(q, 3); // tail wraps to slot 0
    const uint32_t nine = 9;
    assert(q.pushFront(&nine));
    assert(get(q) == 9);
    assert(get(q) == 2);
    assert(get(q) == 3);

    // clear() drops everything.
    put(q, 5);
    q.clear();
    assert(q.size() == 0);
    assert(!q.popFront(&empty));

    printf("REST queue tests passed\n");
    return 0;
}
