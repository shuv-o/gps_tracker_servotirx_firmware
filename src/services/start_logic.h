#pragma once
// The first minutes of a drive (pure, host-tested in test/start_host). Since 1.8.5.
//
// Why: someone who opens the map when the car sets off wants to see it move at once. Without
// this the tracker reports every rpt_move_s (10 s) and starts with that only after 10 s of
// movement. So from the first movement the position goes out every second for rpt_start_s, as
// in live mode, whether or not the map is open.
//
// One start = the ignition goes on, or (cars whose ignition can not be read) the vehicle moves
// after standing for STOOD_MS. A traffic light is not a start. Waiting with the engine on costs
// nothing: the time counts from the first movement.
#include <stdint.h>

namespace report {

class StartWatch {
 public:
  static constexpr uint32_t STOOD_MS = 300000;  // ignition not readable: stood this long = parked
  static constexpr uint32_t SURE_MS = 2000;     // and a wandering GNSS speed is not a start

  // Every second. moving = raw (not debounced). True while positions go out every second.
  bool feed(uint32_t now, bool readable, bool ign, bool moving, uint32_t lenMs) {
    if (readable) {
      if (ign && !ign_) armed_ = true;
      if (!ign) armed_ = on_ = false;  // towed, or switched off again
    } else if (!moving && still_ && now - stillAt_ >= STOOD_MS) {
      armed_ = true;
    }
    ign_ = ign;
    if (moving) {
      if (still_ || !moved_) moveAt_ = now;
      moved_ = true;
      still_ = false;
      if (armed_ && now - moveAt_ >= (readable ? 0 : SURE_MS)) {
        armed_ = false;
        on_ = lenMs > 0;
        since_ = now;
      }
    } else if (!still_) {
      still_ = true;
      stillAt_ = now;
    }
    if (on_ && now - since_ >= lenMs) on_ = false;
    return on_;
  }

 private:
  uint32_t stillAt_ = 0, moveAt_ = 0, since_ = 0;
  bool ign_ = false, armed_ = false, still_ = false, moved_ = false, on_ = false;
};

}  // namespace report
