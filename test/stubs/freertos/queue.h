// Host-test stub: a plain in-memory FIFO standing in for a FreeRTOS queue, so
// tests can inspect which commands the comms side queued for the flight task.
#pragma once
#include <stddef.h>
#include <string.h>
#include <vector>
#include "FreeRTOS.h"

struct StubQueue {
    size_t itemSize;
    size_t depth;
    std::vector<std::vector<unsigned char>> items;
};
typedef StubQueue* QueueHandle_t;

inline QueueHandle_t xQueueCreate(size_t depth, size_t itemSize) {
    return new StubQueue{itemSize, depth, {}};
}
inline BaseType_t xQueueSend(QueueHandle_t q, const void* item, TickType_t) {
    if (!q || q->items.size() >= q->depth) return 0;
    q->items.emplace_back((const unsigned char*)item, (const unsigned char*)item + q->itemSize);
    return pdPASS;
}
inline BaseType_t xQueueReceive(QueueHandle_t q, void* item, TickType_t) {
    if (!q || q->items.empty()) return 0;
    memcpy(item, q->items.front().data(), q->itemSize);
    q->items.erase(q->items.begin());
    return pdPASS;
}
