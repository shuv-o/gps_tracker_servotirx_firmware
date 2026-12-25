#include "services/obd/isotp.h"
#include "core/deadline.h"
#include "core/supervisor.h"

namespace isotp {

static FrameHook s_hook = nullptr;
static const uint8_t PAD = 0x00;

void setHook(FrameHook h) { s_hook = h; }

uint32_t functionalId(bool ext) { return ext ? 0x18DB33F1 : 0x7DF; }

uint32_t requestIdFor(bool ext, uint32_t rid) {
  if (!ext) return rid - 8;
  uint8_t ecu = rid & 0xFF;               // 0x18DAF1xx -> 0x18DAxxF1
  return 0x18DA00F1 | ((uint32_t)ecu << 8);
}

bool isResponseId(bool ext, uint32_t id) {
  return ext ? (id & 0xFFFFFF00) == 0x18DAF100 : (id >= 0x7E8 && id <= 0x7EF);
}

// Where a request goes and which answers belong to it.
struct Route {
  bool ext;
  uint32_t tx;
  uint32_t rx;    // 0 = any OBD responder (functional request)
  bool any;       // rx outside the OBD answer range (car profile)
  uint8_t ofs;    // 1 = extended addressing: every frame starts with an address byte
  uint8_t x, y;   // that byte in our frames / in theirs
  uint8_t waits;  // how often the unit may ask for 5 s more (7F xx 78)
};

static bool tx(Tcan4550& can, bool ext, uint32_t id, const uint8_t* d, uint8_t n) {
  CanFrame f{};
  f.id = id;
  f.ext = ext;
  f.dlc = 8;
  for (uint8_t i = 0; i < 8; i++) f.data[i] = i < n ? d[i] : PAD;
  return can.send(f);
}

bool sendSingle(Tcan4550& can, bool ext, uint32_t txId, const uint8_t* req, uint8_t reqLen) {
  uint8_t b[8];
  b[0] = reqLen & 0x0F;
  memcpy(b + 1, req, reqLen);
  return tx(can, ext, txId, b, reqLen + 1);
}

static bool matches(const uint8_t* req, uint8_t reqLen, const uint8_t* r, size_t n) {
  if (n < 1) return false;
  if (r[0] == 0x7F) return n >= 2 && r[1] == req[0];
  if (r[0] != (uint8_t)(req[0] + 0x40)) return false;
  // modes 01/02/09 echo the PID, 06 the MID, 22 echoes two DID bytes (a late answer to an
  // earlier request of the same mode is not taken for this one - diag reads many PIDs)
  if ((req[0] == 0x01 || req[0] == 0x02 || req[0] == 0x06 || req[0] == 0x09) && reqLen >= 2)
    return n >= 2 && r[1] == req[1];
  if (req[0] == 0x19 && reqLen >= 2) return n >= 2 && r[1] == req[1];  // UDS: echoes the sub-function
  if (req[0] == 0x21 && reqLen >= 2) return n >= 2 && r[1] == req[1];  // KWP2000: echoes the local id
  if (req[0] == 0x22 && reqLen >= 3) return n >= 3 && r[1] == req[1] && r[2] == req[2];
  return true;
}

static int exchange(Tcan4550& can, const Route& rt, const uint8_t* req, uint8_t reqLen, uint8_t* resp, size_t cap,
                    uint32_t timeoutMs, uint32_t* fromId, uint8_t* nrc) {
  const bool ext = rt.ext;
  const uint8_t o = rt.ofs;
  sup::feed();
  // flush stale frames
  CanFrame f;
  while (can.receive(f)) if (s_hook) s_hook(f);
  uint8_t sf[8];
  if (reqLen == 0 || reqLen > 7 - o) return TX_FAIL;
  sf[0] = rt.x;  // overwritten without extended addressing
  sf[o] = reqLen;
  memcpy(sf + o + 1, req, reqLen);
  if (!tx(can, ext, rt.tx, sf, o + 1 + reqLen)) return TX_FAIL;

  uint32_t deadline = after(timeoutMs);
  uint32_t lockedId = 0;   // ECU we are assembling a multi-frame message from
  size_t total = 0, got = 0;
  uint8_t nextSeq = 1;
  uint8_t pendingExt = 0;

  while (!due(deadline)) {
    if (!can.receive(f)) {
      uint32_t left = deadline - millis();  // due() is false: deadline is still ahead
      can.waitRx(left > 20 ? 20 : (left ? left : 1));  // sleeps until nINT (capped: watchdog feed, deadline)
      continue;
    }
    if (f.ext != ext || (!rt.any && !isResponseId(ext, f.id)) || (rt.rx && f.id != rt.rx) ||
        (lockedId && f.id != lockedId) || (o && f.data[0] != rt.y)) {
      if (s_hook) s_hook(f);
      continue;
    }
    const uint8_t* d = f.data + o;
    uint8_t type = d[0] >> 4;
    if (type == 0 && !lockedId) {                       // single frame
      uint8_t n = d[0] & 0x0F;
      if (n == 0 || n > 7 - o) continue;
      if (!matches(req, reqLen, d + 1, n)) { if (s_hook) s_hook(f); continue; }
      if (d[1] == 0x7F) {
        if (d[3] == 0x78 && ++pendingExt <= rt.waits) { deadline = after(5000); sup::feed(); continue; }  // response pending
        if (nrc) *nrc = d[3];
        if (fromId) *fromId = f.id;
        return NEGATIVE;
      }
      n = min<size_t>(n, cap);
      memcpy(resp, d + 1, n);
      if (fromId) *fromId = f.id;
      return n;
    }
    if (type == 1 && !lockedId) {                       // first frame
      total = ((d[0] & 0x0F) << 8) | d[1];
      if (total < (size_t)(8 - o) || !matches(req, reqLen, d + 2, 6 - o)) { if (s_hook) s_hook(f); continue; }
      lockedId = f.id;
      got = min<size_t>(6 - o, cap);
      memcpy(resp, d + 2, got);
      uint8_t fc[4] = {rt.x, 0, 0, 0};
      fc[o] = 0x30;                                     // continue, no block limit, STmin 0
      // to the unit that answers: a car profile's ids need not be 8 apart (Nissan: 0x744 / 0x764)
      tx(can, ext, rt.any ? rt.tx : requestIdFor(ext, f.id), fc, 3 + o);
      nextSeq = 1;
      deadline = after(1000);                       // N_Cr
      continue;
    }
    if (type == 2 && lockedId) {                        // consecutive frame
      if ((d[0] & 0x0F) != nextSeq) return SEQUENCE;
      nextSeq = (nextSeq + 1) & 0x0F;
      for (int i = 1; i < 8 - o && got < total; i++)
        if (got < cap) resp[got++] = d[i]; else got++;
      if (got >= total) {
        if (fromId) *fromId = lockedId;
        return min(total, cap);
      }
      deadline = after(1000);
      sup::feed();
    }
  }
  return TIMEOUT;
}

int request(Tcan4550& can, bool ext, uint32_t txId, const uint8_t* req, uint8_t reqLen, uint8_t* resp, size_t cap,
            uint32_t rxFilter, uint32_t timeoutMs, uint32_t* fromId, uint8_t* nrc) {
  return exchange(can, {ext, txId, rxFilter, false, 0, 0, 0, 6}, req, reqLen, resp, cap, timeoutMs, fromId, nrc);
}

int requestUnit(Tcan4550& can, const Unit& u, const uint8_t* req, uint8_t reqLen, uint8_t* resp, size_t cap,
                uint32_t timeoutMs, uint8_t* nrc) {
  if (!u.rx) return TX_FAIL;
  return exchange(can, {u.tx > 0x7FF, u.tx, u.rx, true, (uint8_t)(u.hasX ? 1 : 0), u.x, u.y, 1}, req, reqLen, resp, cap,
                  timeoutMs, nullptr, nrc);
}

int requestAny(Tcan4550& can, uint32_t tx, uint32_t rx, const uint8_t* req, uint8_t reqLen, uint8_t* resp, size_t cap,
               uint32_t timeoutMs, uint32_t* from, uint8_t* nrc) {
  return exchange(can, {tx > 0x7FF, tx, rx, true, 0, 0, 0, 1}, req, reqLen, resp, cap, timeoutMs, from, nrc);
}

}  // namespace isotp
