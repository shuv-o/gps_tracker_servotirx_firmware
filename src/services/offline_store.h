#pragma once
// Store-and-forward queue in flash (LittleFS) for messages produced while MQTT is
// unreachable: a main queue and a priority queue (sealed alerts, driving events, DTCs),
// capacity scaled to the partition. Record format, priority rule and the "dly" delay
// marker: services/offline_logic.h. Each queue drops its own oldest segment when full.
// Thread safe.
#include <Arduino.h>
#include "core/msgbus.h"

namespace offline {
bool begin();
bool store(const OutMsg* m);
// Peek the oldest record (allocates an OutMsg). Call ack() after it was sent.
OutMsg* peek();
void ack();            // drop the record returned by the last peek()
uint32_t count();      // records waiting (both queues)
uint32_t priorityCount();  // of which in the priority queue
uint32_t capacityBytes();  // segment capacity of both queues
uint32_t bytes();      // bytes used
bool ready();          // LittleFS mounted and the queues opened (factory test)
void clear();
}  // namespace offline
