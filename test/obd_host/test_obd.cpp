// Host test of services/obd/obd_logic.h (does the car answer, fuel from the air flow).
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <cstring>
#include "services/obd/obd_logic.h"
using namespace obd;
static int fails = 0, n = 0;
static void check(bool c, const char* what) { n++; if (!c) { fails++; std::printf("FAIL %s\n", what); } }
static bool near(float a, float b) { return std::fabs(a - b) < 0.01f; }

static void reply() {
  ReplyWatch w;
  check(w.get() == Reply::Unknown && !replyName(w.get()), "starts unknown, not reported");
  for (int i = 0; i < 200; i++) check(!w.failed(false, i & 1, false), "parked: silence is normal");
  check(w.retryMs() == ReplyWatch::RETRY_MS, "unknown: asked often");
  check(!w.failed(true, true, false) && !w.failed(true, false, false), "two attempts are not enough");
  check(w.failed(true, false, false) && w.get() == Reply::None, "traffic heard once: nobody answers");
  check(w.retryMs() == ReplyWatch::SETTLED_MS, "then asked rarely");
  check(!w.failed(true, true, false), "reported once");
  check(w.answered() && w.get() == Reply::Ok && !w.answered(), "a later answer corrects it");
  for (int i = 0; i < 50; i++) check(!w.failed(true, i & 1, false), "towed with the ignition off: still ok");
  check(w.replugged() && w.get() == Reply::Unknown, "plugged in again: maybe another car");

  ReplyWatch k;
  k.failed(true, false, false); k.failed(true, false, false);
  check(k.failed(true, false, false) && k.get() == Reply::NoCan, "never any traffic: no CAN");
  check(k.failed(true, true, false) && k.get() == Reply::None, "traffic after all");
  ReplyWatch s((uint8_t)Reply::None);
  for (int i = 0; i < 5; i++) check(!s.failed(true, false, false), "stored 'none' is not weakened by a quiet drive");

  ReplyWatch f;
  f.failed(false, true, true); f.failed(false, true, true);
  check(f.failed(false, true, true) && f.get() == Reply::Refused, "refusals count also while standing");
  for (int i = 0; i < 20; i++) f.failed(true, true, false);
  check(f.get() == Reply::Refused, "silence does not replace a refusal");
  check(finalRefusal(0x11) && finalRefusal(0x12) && !finalRefusal(0x21) && !finalRefusal(0x22), "refusal codes");

  check(ReplyWatch(4).get() == Reply::NoCan && ReplyWatch(5).get() == Reply::Unknown &&
        ReplyWatch(255).get() == Reply::Unknown, "bad stored value");
  check(!std::strcmp(replyName(Reply::Ok), "ok") && !std::strcmp(replyName(Reply::NoCan), "no_can"), "names");
}

static void fuel() {
  check(near(fuelLph(3.21f, 0, -1), 1.055f), "petrol, as before 1.8.3");
  check(near(fuelLph(10, 0.8f, 1), fuelLph(10, 0, 1) / 0.8f), "rich mixture");
  check(near(fuelLph(10, 1.99f, 1), fuelLph(10, 0, 1)) && near(fuelLph(10, NAN, 1), fuelLph(10, 0, 1)), "odd lambda ignored");
  check(fuelLph(10, 0, 4) < 0 && fuelLph(10, 0, 19) < 0 && fuelLph(10, 0, 6) < 0, "diesel and gas: no estimate");
  check(fuelLph(10, 0, 3) > fuelLph(10, 0, 1) && fuelLph(10, 0, 17) > 0, "ethanol, petrol hybrid");
  check(fuelLph(0, 0, 17) == 0 && fuelLph(NAN, 0, 1) < 0 && fuelLph(-1, 0, 1) < 0, "engine off, bad flow");
  TripFuel t;
  check(!t.known(), "no source: not known");
  t.add(-1, false, 5);
  check(!t.known(), "no estimate: still not known");
  t.add(0, true, 5);
  check(t.known() && t.litres() == 0 && !std::strcmp(t.source(), "rate"), "electric: known and zero");
  for (int i = 0; i < 3600; i++) t.add(6, true, 1);
  check(near(t.litres(), 6), "6 L/h for an hour");
  t.add(6, false, 1);
  check(!std::strcmp(t.source(), "est"), "one estimated part: an estimate");
}

static void busMemory() {
  BusMemory b;
  check(!b.certain() && b.pack() == 0, "nothing known at first");
  check(b.found(500, true) && b.certain(), "first car: store");
  check(!b.found(500, true), "same again: no flash write");
  BusMemory r;
  r.load(b.pack());
  check(r.certain() && r.kbps() == 500 && r.ext(), "known after a restart");
  r.doubt();
  check(!r.certain() && r.kbps() == 500, "in doubt: search everything, the old one first");
  check(r.found(250, false) && r.certain() && r.kbps() == 250 && !r.ext(), "another car");
  const uint32_t bads[] = {0u, 0x10000u, 0xFFFFFFFFu, 125u, 0x101F5u};
  for (uint32_t bad : bads) {
    r.load(bad);
    check(!r.certain() && r.kbps() == 0 && !r.ext(), "bad stored value: not known");
  }
}

static void probeWait() {
  ProbeWait w;
  check(w.start(0, 60, 900) == 60, "power-on: from the start");
  int32_t s = 0;
  for (int i = 0; i < 10; i++) s = w.unanswered(60, 900);
  check(s == 900, "grows to the longest");
  ProbeWait a;
  check(a.start(s, 60, 900) == 900, "goes on after a deliberate restart");
  check(a.start(-5, 60, 900) == 60 && a.start(INT32_MAX, 60, 900) == 900, "garbage is limited");
  check(a.unanswered(60, INT32_MAX) == 1800, "no overflow");
  check(a.start(0, 600, 300) == 300 || a.get() >= 60, "odd settings stay sane");
  check(a.reset(60) == 60, "the car answered: from the start");
}

static void testWake() {
  const uint32_t S = 1000;
  for (uint32_t t0 : {0u, 0xFFFFFFFFu - 30 * S}) {
    WakePace w;
    check(w.retryMs(t0, 20000, false, true) == 20000, "silent car: as before");
    w.ignitionOff(t0);
    for (uint32_t s = 1; s < 50; s += 5) w.heard(t0 + s * S);
    check(!w.waking(t0 + 50 * S), "traffic after the ignition went off: going to sleep");
    w.heard(t0 + 600 * S);
    check(w.waking(t0 + 600 * S) && w.retryMs(t0 + 600 * S, 20000, false, true) == 5000, "door after a silence");
    check(w.retryMs(t0 + 601 * S, 300000, true, true) == 300000, "a car that never answers keeps its pause");
    check(w.retryMs(t0 + 601 * S, 20000, false, false) == 20000, "bus not known: not searched more often");
    for (uint32_t s = 601; s < 900; s += 2) w.heard(t0 + s * S);
    check(!w.waking(t0 + 900 * S) && w.retryMs(t0 + 900 * S, 20000, false, true) == 20000, "2 minutes at most");
    w.heard(t0 + 1000 * S);
    check(w.waking(t0 + 1000 * S), "the next silence and door");
  }
}

static void leaving() {
  using obd::LeaveHint;
  const uint32_t S = 1000, MIN = 60 * S;
  for (uint32_t t0 : {0u, 0xFFFFFFFFu - 20 * MIN}) {
    {  // 2027-01-01: days in a garage, 0-2 satellites, then 2, 5, 7 when it drives out
      LeaveHint h;
      h.parked(t0);
      h.cell(t0, 11, false);
      int asked = 0;
      for (uint32_t t = 0; t < 30 * MIN; t += 30 * S) { h.sky(t0 + t, t / S % 4 ? 2 : 0); asked += h.ask(t0 + t); }
      check(asked == 0, "garage: never asked because of nothing");
      const uint32_t out = t0 + 30 * MIN;
      h.sky(out, 4); check(!h.ask(out), "4 satellites prove nothing");
      h.sky(out + 30 * S, 5); check(h.ask(out + 30 * S), "satellites appear slowly: asked");
      check(!h.ask(out + 31 * S) && h.ask(out + 60 * S) && !h.ask(out + 95 * S), "once more after 30 s, then quiet");
    }
    {  // a new mobile cell
      LeaveHint h;
      h.parked(t0);
      for (uint32_t c = 1; c <= 3; c++) h.cell(t0 + c * S, c, false);
      check(!h.ask(t0 + 4 * S), "cells of the first minutes are learned");
      for (uint32_t t = 6 * MIN; t < 60 * MIN; t += 5 * S) h.cell(t0 + t, 1 + t / S % 3, false);
      check(!h.ask(t0 + 60 * MIN), "changing between known cells is normal while parked");
      h.cell(t0 + 60 * MIN, 0, false); check(!h.ask(t0 + 60 * MIN), "cell not known");
      h.cell(t0 + 60 * MIN, 9, true); check(!h.ask(t0 + 60 * MIN), "with a fix GNSS decides");
      h.cell(t0 + 61 * MIN, 10, false); check(h.ask(t0 + 61 * MIN), "never heard here: asked");
      h.parked(t0 + 62 * MIN); check(!h.ask(t0 + 62 * MIN), "parked again: starts over");
    }
    {  // surroundings that change all the time must not keep the car awake
      LeaveHint h;
      h.parked(t0);
      int asked = 0;
      for (uint32_t t = 0; t < 24 * 60 * MIN; t += 5 * S) { h.cell(t0 + t, 100 + t / S, false); asked += h.ask(t0 + t); }
      check(asked > 20 && asked <= 2 * (4 + 96 + 2), "a day of new cells: limited");
    }
  }
}

static void listening() {
  using obd::listenErrors;
  check(!listenErrors(4, 4, 7), "old errors on a silent bus: the car may be asked (2027-01-01)");
  check(!listenErrors(0, 0, 0) && !listenErrors(127, 127, 7), "nothing new");
  check(!listenErrors(5, 3, 0), "counter goes down with good frames");
  check(listenErrors(4, 5, 7), "new errors: wrong bitrate");
  check(listenErrors(127, 127, 6) && listenErrors(0, 0, 3), "last error code alone is enough");
}

int main() {
  listening();
  leaving();
  testWake();
  busMemory();
  probeWait();
  reply();
  fuel();
  std::printf("obd_logic: %d checks, %d failed\n", n, fails);
  return fails != 0;
}
