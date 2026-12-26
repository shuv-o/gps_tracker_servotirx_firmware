#pragma once
// Firmware image brought by a member's phone (web portal docs/E2EE_PROTOCOL.md §14.9, since
// 1.8.2). Pure parts, host-tested in test/fwsig_host; ota.cpp is the device glue.
//
//   app: begin(version, size, sha256, sig) -> ota.cpp checks signature + version
//        -> PhoneImage::begin -> offset to go on from
//        pieces in order       -> PhoneImage::piece -> flash, hash
//        last piece            -> size + SHA-256 checked -> ready()
//   InstallGate: the restart waits until the vehicle is parked.
//
// A broken connection changes nothing here: the same image goes on where it stopped, until the
// tracker restarts. The new image is not bootable before ota.cpp finishes it.
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "services/fw_sig.h"

namespace ota {

class PhoneImage {
 public:
  struct Flash {
    virtual ~Flash() {}
    virtual bool begin(uint32_t size) = 0;
    virtual bool write(const uint8_t* p, size_t n) = 0;
    virtual void abort() = 0;
  };
  static constexpr size_t MAX_PIECE = 4096;
  static constexpr uint32_t STALE_MS = 60000;  // nothing for so long: another way may take over

  explicit PhoneImage(Flash& f) : f_(f) {}

  // nullptr = go on from `at`, else the reason (§14.9)
  const char* begin(const fwsig::Signed& s, uint32_t now, uint32_t& at) {
    if (st_ == St::Idle || memcmp(s.sha256, sig_.sha256, sizeof s.sha256) || s.size != sig_.size) {
      drop();
      if (!s.size || !f_.begin(s.size)) return "flash";
      sig_ = s;
      done_ = 0;
      hash_.reset();
      st_ = St::Receiving;
    }
    last_ = now;
    at = done_;
    return nullptr;
  }

  const char* piece(uint32_t offset, const uint8_t* p, size_t n, uint32_t now, uint32_t& at) {
    if (st_ != St::Receiving || !n || n > MAX_PIECE || offset != done_ || n > sig_.size - done_) return "bad";
    if (!f_.write(p, n)) {
      drop();
      return "flash";
    }
    hash_.update(p, n);
    done_ += (uint32_t)n;
    last_ = now;
    at = done_;
    if (done_ < sig_.size) return nullptr;
    uint8_t d[fwsig::HASH_LEN];
    hash_.finish(d);
    if (!hash_.ok() || memcmp(d, sig_.sha256, sizeof d)) {
      drop();
      return "hash";
    }
    st_ = St::Ready;
    return nullptr;
  }

  bool ready() const { return st_ == St::Ready; }
  bool receiving(uint32_t now) const { return st_ == St::Receiving && now - last_ < STALE_MS; }
  const char* version() const { return sig_.version; }
  void drop() {
    if (st_ != St::Idle) f_.abort();
    st_ = St::Idle;
    done_ = 0;
  }
  // finished by the caller (installed): nothing to abort any more
  void taken() { st_ = St::Idle; }

 private:
  enum class St : uint8_t { Idle, Receiving, Ready };
  Flash& f_;
  fwsig::Signed sig_{};
  fwsig::Sha256Stream hash_;
  uint32_t done_ = 0, last_ = 0;
  St st_ = St::Idle;
};

// May the tracker restart into the new image now? Fed about once a second.
class InstallGate {
 public:
  static constexpr uint32_t PARKED_MS = 10000;   // ignition off, not moving
  static constexpr uint32_t STILL_MS = 60000;    // ignition not known (no vehicle data)
  bool step(uint32_t now, bool moving, bool ignitionKnown, bool ignitionOn) {
    if (moving || (ignitionKnown && ignitionOn)) {
      still_ = false;
      return false;
    }
    if (!still_) since_ = now;
    still_ = true;
    return now - since_ >= (ignitionKnown ? PARKED_MS : STILL_MS);
  }
  void reset() { still_ = false; }

 private:
  uint32_t since_ = 0;
  bool still_ = false;
};

// Was the tracker without its server for so long that a new image cannot be expected to reach
// it either? Right after a start nobody knows yet: known() is false.
class ServerContact {
 public:
  static constexpr uint32_t GONE_MS = 10 * 60000;
  void step(uint32_t now, bool connected) {
    if (connected) { seen_ = true; last_ = now; }
  }
  bool gone(uint32_t now) const { return now - last_ >= GONE_MS; }
  bool known(uint32_t now) const { return seen_ || gone(now); }

 private:
  uint32_t last_ = 0;  // 0 = start of the tracker
  bool seen_ = false;
};

}  // namespace ota
