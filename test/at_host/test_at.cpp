// AT channel reader (src/drivers/at_channel.cpp) against a scripted modem: USSD answers that
// span several UART lines, broken ones, and that nothing after them is lost.
#include "drivers/at_channel.h"
#include "core/privacy.h"
#include <vector>

static uint32_t s_now = 1000;
struct Ev { uint32_t at; std::string data; };
static std::deque<Ev> s_script;
static HardwareSerial s_port;
static std::vector<std::string> s_urcs;
static std::string s_log;
static int s_pass = 0, s_fail = 0;
#define CHECK(x) do { if (x) s_pass++; else { s_fail++; printf("FAIL %d: %s\n", __LINE__, #x); } } while (0)

uint32_t millis() { return s_now; }
static void deliver() {
  while (!s_script.empty() && (int32_t)(s_now - s_script.front().at) >= 0) {
    for (char c : s_script.front().data) s_port.rx.push_back(c);
    s_script.pop_front();
  }
}
// moves to the next scripted bytes, or by the whole wait
void fakeWait(uint32_t ms) {
  uint32_t to = s_now + (ms ? ms : 1);
  if (!s_script.empty() && (int32_t)(to - s_script.front().at) > 0) to = std::max(s_now, s_script.front().at);
  s_now = to;
  deliver();
}
void testLog(const char* fmt, ...) {
  char b[2000];
  va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof b, fmt, ap); va_end(ap);
  s_log += b; s_log += '\n';
}
namespace privacy { bool active() { return true; } }
static void onUrc(const char* l) { s_urcs.push_back(l); }
static void say(uint32_t inMs, const std::string& d) { s_script.push_back({s_now + inMs, d}); }
static void idle(AtChannel& at, uint32_t ms) { uint32_t e = s_now + ms; while ((int32_t)(e - s_now) > 0) { at.poll(); fakeWait(20); } at.poll(); }

int main() {
  static AtChannel at;
  at.begin(s_port, 0, 0, 115200);
  at.setUrcHandler(onUrc);
  AtResp r;

  // answer after OK, menu in three pieces, blank line kept, next URC intact
  say(5, "\r\nOK\r\n");
  CHECK(at.cmd(1000, &r, "AT+CUSD=1,\"%s\",15", "*222#") == At::OK);
  CHECK(s_port.tx == "AT+CUSD=1,\"*222#\",15\r");
  say(100, "\r\n+CUSD: 1,\"1. Balance\r\n2. Pa");
  say(300, "cks\r\n\r\n3. SECRET\",15\r\n\r\n+CMTI: \"SM\",3\r\n");
  idle(at, 600);
  CHECK(s_urcs.size() == 2);
  CHECK(s_urcs[0] == "+CUSD: 1,\"1. Balance\n2. Packs\n\n3. SECRET\",15");
  CHECK(s_urcs[1] == "+CMTI: \"SM\",3");

  // answer in the middle of another command: that command still gets its own result
  s_urcs.clear();
  say(5, "+CUSD: 0,\"Tk 1\r\nOK\r\nBye\",15\r\n+CSQ: 20,99\r\nOK\r\n");
  CHECK(at.cmd(1000, &r, "AT+CSQ") == At::OK && r.has("+CSQ: 20,99") && !r.has("Bye"));
  CHECK(s_urcs.size() == 1 && s_urcs[0] == "+CUSD: 0,\"Tk 1\nOK\nBye\",15");

  // answer before OK: in the response, joined
  s_urcs.clear();
  say(5, "+CUSD: 1,\"A\r\nB\",15\r\nOK\r\n");
  CHECK(at.cmd(1000, &r, "AT+CUSD=1,\"1\",15") == At::OK && r.has("+CUSD: 1,\"A\nB\",15\nOK") == false && r.has("A\nB\",15"));

  // refused: the reason is kept word for word
  say(5, "\r\n+CME ERROR: unexpected data value\r\n");
  CHECK(at.cmd(1000, &r, "AT+CUSD=1,\"*1#\",15") == At::ERROR);
  CHECK(!strcmp(at.lastError(), "+CME ERROR: unexpected data value"));

  // closing quote never comes: given up after a second, later lines are not swallowed
  s_urcs.clear();
  say(5, "+CUSD: 1,\"broken SECRET\r\n");
  idle(at, 1500);
  say(5, "OK\r\n");
  CHECK(at.cmd(1000, &r, "AT") == At::OK);
  idle(at, 50);
  CHECK(s_urcs.size() == 1 && s_urcs[0].rfind("+CUSD: 1,\"broken", 0) == 0);

  // endless text: bounded by the buffer, reader recovers
  s_urcs.clear();
  say(5, "+CUSD: 1,\"" + std::string(3000, 'x') + "\r\n");
  say(1200, "+CMTI: \"SM\",4\r\n");
  idle(at, 2500);
  CHECK(s_urcs.size() == 2 && s_urcs[1] == "+CMTI: \"SM\",4");

  // full-length answer as UCS2 hex: 182 characters (was cut at 600 bytes up to 1.5.0)
  s_urcs.clear();
  std::string hex;
  for (int i = 0; i < 182; i++) hex += "0041";
  say(5, "+CUSD: 0,\"" + hex + "\",72\r\n");
  idle(at, 100);
  CHECK(s_urcs.size() == 1 && s_urcs[0] == "+CUSD: 0,\"" + hex + "\",72");

  CHECK(s_log.find("SECRET") == std::string::npos && s_log.find("*222#") == std::string::npos);
  printf("at_host: %d passed, %d failed\n", s_pass, s_fail);
  return s_fail ? 1 : 0;
}
