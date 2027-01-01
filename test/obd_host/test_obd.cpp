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

static void units() {
  uint32_t hy[3] = {0x18DAF10E, 0x18DAF11D, 0x18DAF110};
  engineFirst(hy, 3, true);
  check(hy[0] == 0x18DAF110 && hy[1] == 0x18DAF10E && hy[2] == 0x18DAF11D, "29-bit: the engine (10) before the hybrid unit (0E)");
  uint32_t no[2] = {0x18DAF128, 0x18DAF10E};
  engineFirst(no, 2, true);
  check(no[0] == 0x18DAF10E, "no engine unit: lowest address, as before");
  uint32_t sh[3] = {0x7EA, 0x7E9, 0x7E8};
  engineFirst(sh, 3, false);
  check(sh[0] == 0x7E8 && sh[1] == 0x7E9 && sh[2] == 0x7EA, "11-bit: as before");
  engineFirst(sh, 0, false);

  static PidUnits p;
  const uint8_t engine[4] = {0x08, 0x10, 0x00, 0x00}, hybrid[4] = {0x08, 0x08, 0x00, 0x01};  // 05 0C / 05 0D 20
  p.claim(0, 0x00, engine);
  p.claim(1, 0x00, hybrid);
  check(p.unit(0x05) == 0 && p.unit(0x0C) == 0 && p.unit(0x0D) == 1 && p.unit(0x0F) == -1, "main unit first, gaps from the other");
  const uint8_t last[4] = {0xFF, 0xFF, 0xFF, 0xFF};
  p.claim(1, 0xE0, last);
  p.claim(8, 0, last);
  p.claim(-1, 0, last);
  check(p.unit(0xFF) == 1 && p.unit(0xE0) == -1 && p.unit(0x0F) == -1, "last range and bad unit: in bounds");

  check(p.main() == 0, "engine speed in the first unit: it stays the main one");
  static PidUnits q;
  check(q.main() == 0, "nothing known: as it is");
  const uint8_t none[4] = {0x80, 0, 0, 0}, speed[4] = {0, 0x08, 0, 0};
  q.claim(0, 0, none);
  q.claim(1, 0, speed);
  check(q.main() == 1, "speed only in the second");
  q.claim(2, 0, engine);
  check(q.main() == 2, "engine speed counts more");

  const uint32_t t = 0xFFFFF000u;  // over the wrap of millis()
  p.refused(0x0C, false, t);
  check(p.unit(0x0C) == 0 && !p.due(0x0C, t) && !p.due(0x0C, t + 59999) && p.due(0x0C, t + 60000), "not now: asked again after a minute");
  check(p.due(0x0C, t + 60001) && p.due(0x05, t), "others go on");
  p.refused(0x05, false, t);
  check(p.unit(0x05) == 1 && p.due(0x05, t), "another unit has it: takes over at once");
  p.refused(0x05, true, t);
  check(p.unit(0x05) == -1, "final: not asked any more");
  p.refused(0x05, true, t);
  p.pause(0x0D, t);
  p.clear();
  check(p.unit(0x0D) == -1 && p.due(0x0D, t), "next drive starts new");
}

static void air() {
  check(airFlow(0, 2000, 50, 50, 30) < 0 && airFlow(1500, 2000, -1, -1, 30) < 0, "size or values not known: no estimate");
  check(airFlow(1500, NAN, 50, 50, 30) < 0 && airFlow(1500, 2000, NAN, NAN, 30) < 0, "bad values");
  check(airFlow(1500, 0, -1, 100, 30) == 0, "hybrid with the engine stopped: no fuel");
  check(std::fabs(airFlow(1500, 2000, 50, -1, 30) - 14.8f) < 0.01f, "from the load: 1.5 L, 2000 rpm, 50 %");
  const float m = airFlow(1500, 2000, -1, 50, 25);
  check(m > 11 && m < 12.5f, "from the pressure: 1.5 L, 2000 rpm, 50 kPa");
  check(airFlow(1500, 2000, 50, 90, 25) == airFlow(1500, 2000, 50, -1, 25), "the load is preferred");
  check(airFlow(1500, 2000, -1, 50, 60) < m, "warm air is thinner");
  const float idle = fuelLph(airFlow(1500, 800, -1, 30, 40), 0, 17);
  check(idle > 0.3f && idle < 1.2f, "idle of a 1.5 L engine is plausible");
}

int main() {
  units();
  air();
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
