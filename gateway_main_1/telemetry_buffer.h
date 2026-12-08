#pragma once
// ============================================================================
//  Store-and-forward buffer for telemetry (kept in RAM).
//
//  When MQTT is down the gateway keeps the JSON payloads (each one carries its own "ts")
//  here and sends them, oldest first, as soon as the connection is back. ThingsBoard
//  stores every record at the time in "ts", so the graphs have no hole.
//
//  - holds at most CAP records; when full, or when free heap drops below minFree,
//    the OLDEST record is dropped so the newest data is always kept
//  - RAM only: records are lost if the gateway reboots or loses power
//  - no Arduino / MQTT dependency, so it can be tested on a PC (tools/test_buffer.cpp)
// ============================================================================
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

template <int CAP>
class TelemetryBuffer {
 public:
  // freeHeap: current free heap in bytes (ESP.getFreeHeap()); minFree: keep at least this much free
  void store(const char *json, uint32_t freeHeap, uint32_t minFree) {
    if (count_ == CAP || freeHeap < minFree) dropOldest();   // make room: the newest record wins
    char *c = (char *)malloc(strlen(json) + 1);
    if (!c) return;
    strcpy(c, json);
    ring_[(head_ + count_) % CAP] = c;
    count_++;
  }

  const char *oldest() const { return count_ ? ring_[head_] : nullptr; }

  void dropOldest() {
    if (!count_) return;
    free(ring_[head_]);
    ring_[head_] = nullptr;
    head_ = (head_ + 1) % CAP;
    count_--;
    dropped_++;
  }

  // oldest record was sent successfully: remove it without counting it as dropped
  void popSent() {
    if (!count_) return;
    free(ring_[head_]);
    ring_[head_] = nullptr;
    head_ = (head_ + 1) % CAP;
    count_--;
    sent_++;
  }

  int count() const { return count_; }
  uint32_t dropped() const { return dropped_; }
  uint32_t sent() const { return sent_; }

 private:
  char *ring_[CAP] = {nullptr};
  int head_ = 0, count_ = 0;
  uint32_t dropped_ = 0, sent_ = 0;
};
