#pragma once
// Simulated CAN bus: the test sees every frame that is sent and queues the answers.
#include <Arduino.h>
#include <deque>
#include <functional>
#include <vector>
struct CanFrame { uint32_t id; bool ext; uint8_t dlc; uint8_t data[8]; uint16_t ts; };
class Tcan4550 {
 public:
  std::vector<CanFrame> sent;
  std::deque<std::pair<uint32_t, CanFrame>> rx;  // due time, frame
  std::function<void(const CanFrame&)> onSend;
  bool send(const CanFrame& f) { sent.push_back(f); if (onSend) onSend(f); return true; }
  bool receive(CanFrame& f);
  bool waitRx(uint32_t ms);
};
