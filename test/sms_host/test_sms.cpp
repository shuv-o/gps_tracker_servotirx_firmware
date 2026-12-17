// Host test of the SIM inbox core (src/services/sms_pdu.cpp, docs/MQTT_PROTOCOL.md "`sms`
// and `call`"): PDU decoding against vectors from an independent encoder (vectors.h,
// cross-checked with python-gsmmodem), malformed input, JSON payloads, caller id, SIM index
// lists, call merging, and the privacy filter for SMS / call AT lines.
#include <stdio.h>
#include <string.h>

#include <string>

#include "services/offline_logic.h"
#include "core/privacy.h"
#include "services/sms_pdu.h"
#include "vectors.h"

static int s_fail = 0, s_pass = 0;
#define CHECK(c)                                                    \
  do {                                                              \
    if (c) s_pass++;                                                \
    else { s_fail++; printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); } \
  } while (0)

static void vectors() {
  for (const Vec& v : VECS) {
    sms::Message m;
    sms::Result r = sms::decode(v.pdu, m);
    bool ok = r == sms::Result::Ok && !strcmp(m.from, v.from) && !strcmp(m.text, v.text) && m.bin == v.bin &&
              m.sent == v.sent && m.hasPart == v.part &&
              (!v.part || (m.ref == v.ref && m.parts == v.n && m.seq == v.i));
    if (!ok) printf("  vector '%s': r=%d from='%s' text='%s' sent=%u part=%d %u/%u/%u err=%s\n", v.name, (int)r, m.from,
                    m.text, m.sent, m.hasPart, m.ref, m.parts, m.seq, m.err);
    CHECK(ok);
  }
}

static void malformed() {
  sms::Message m;
  CHECK(sms::decode("", m) == sms::Result::Bad);
  CHECK(sms::decode(nullptr, m) == sms::Result::Bad);
  CHECK(sms::decode("0", m) == sms::Result::Bad);             // odd length
  CHECK(sms::decode("ZZ", m) == sms::Result::Bad);            // not hex
  CHECK(sms::decode("0704", m) == sms::Result::Bad);          // SMSC longer than the PDU
  CHECK(sms::decode("0004", m) == sms::Result::Bad);          // no address
  CHECK(sms::decode("00040D91", m) == sms::Result::Bad);      // address cut
  // every prefix of a valid PDU must fail cleanly (ASan checks the reads)
  std::string full = VECS[0].pdu;
  int bad = 0;
  for (size_t n = 2; n < full.size(); n += 2) bad += sms::decode(full.substr(0, n).c_str(), m) == sms::Result::Bad;
  CHECK(bad == (int)(full.size() / 2 - 1));
  // UDL claims more septets than present: "Hello world" is 11 septets in 10 octets (last
  // 20 hex digits), UDL is the octet before them
  std::string lie = full;
  lie.replace(full.size() - 22, 2, "20");
  CHECK(sms::decode(lie.c_str(), m) == sms::Result::Bad);
  // SMS-STATUS-REPORT (MTI 10) and SMS-SUBMIT (01) are not inbox messages
  CHECK(sms::decode("0006", m) == sms::Result::NotDeliver);
  CHECK(sms::decode("0001", m) == sms::Result::NotDeliver);
  // compressed text (DCS bit 5) is refused, the caller forwards the raw PDU
  CHECK(sms::decode("00040B918810173254F600206221710102034205C8329BFD06", m) == sms::Result::Bad);
  CHECK(!strcmp(m.err, "compressed text"));
  // invalid concatenation IE (part 0) is ignored, text still decoded
  // 8-bit ref IE with seq 0: UDHL 5, 00 03 01 02 00, then GSM7 "Hi" after 1 fill bit
  {
    // build: fo 0x44, OA +88017, DCS 0, SCTS, UDL = 7 (header septets) + 2
    std::string pdu = "0044" "05918810F7" "00" "00" "62217101020342" "09" "0500030102" "00" "90A0";
    sms::Message k;
    sms::Result r = sms::decode(pdu.c_str(), k);
    CHECK(r == sms::Result::Ok);
    CHECK(!k.hasPart);
  }
}

static void json() {
  sms::Message m;
  strcpy(m.from, "+8801712345678");
  strcpy(m.text, "a \"quote\" \\ back\nline\x01");
  m.sent = 1797481230;
  std::string j;
  sms::toJson(m, 1797481300, j);
  CHECK(j == "{\"ts\":1797481300,\"sent\":1797481230,\"from\":\"+8801712345678\",\"text\":\"a \\\"quote\\\" \\\\ back\\nline\\u0001\"}");
  m.hasPart = true; m.ref = 42; m.parts = 3; m.seq = 2; m.bin = true;
  sms::toJson(m, 0, j);
  CHECK(j.find(",\"bin\":true,\"part\":{\"ref\":42,\"n\":3,\"i\":2}}") != std::string::npos);
  CHECK(j.rfind("{\"ts\":0,", 0) == 0);
  sms::badJson("00AB", "compressed text", 5, j);
  CHECK(j == "{\"ts\":5,\"pdu\":\"00AB\",\"err\":\"compressed text\"}");
  // UTF-8 passes through unchanged
  sms::Message b;
  CHECK(sms::decode(VECS[2].pdu, b) == sms::Result::Ok);
  sms::toJson(b, 1, j);
  CHECK(j.find(VECS[2].text) != std::string::npos);
}

static void clip() {
  char n[40];
  CHECK(sms::parseClip("+CLIP: \"+8801712345678\",145,\"\",0,\"\",0", n, sizeof n) && !strcmp(n, "+8801712345678"));
  CHECK(sms::parseClip("+CLIP: \"\",128,\"\",0,\"\",0", n, sizeof n) && !strcmp(n, ""));
  CHECK(sms::parseClip("+CLIP: \"01712\\\"x<b>\",129", n, sizeof n) && !strcmp(n, "01712"));  // stops at quote
  CHECK(sms::parseClip("+CLIP: \"12a3\",129", n, sizeof n) && !strcmp(n, "123"));  // digits only
  CHECK(!sms::parseClip("RING", n, sizeof n));
  char tiny[4];
  CHECK(sms::parseClip("+CLIP: \"+8801712345678\",145", tiny, sizeof tiny) && !strcmp(tiny, "+88"));
}

static void indices() {
  uint16_t i[8];
  CHECK(sms::parseIndexList("+CMGD: (0,1,4-6),(0-4)", i, 8) == 5 && i[0] == 0 && i[2] == 4 && i[4] == 6);
  CHECK(sms::parseIndexList("+CMGD: (),(0-4)", i, 8) == 0);
  CHECK(sms::parseIndexList("+CMGD: (3)", i, 8) == 1 && i[0] == 3);
  CHECK(sms::parseIndexList("+CMGD: (0-20)", i, 8) == 8);   // capped
  CHECK(sms::parseIndexList("+CMGD: (5-2)", i, 8) == 0);    // reversed range
  CHECK(sms::parseIndexList("+CMGD: (0-65535)", i, 8) == 0);  // absurd range
  CHECK(sms::parseIndexList("garbage", i, 8) == 0);
  CHECK(sms::parseIndexList("+CMGD: (1,2", i, 8) == 0);     // no closing parenthesis
}

static void calls() {
  sms::CallTracker t;
  char n[40];
  CHECK(!t.pending());
  t.onRing(1000);
  CHECK(t.pending() && !t.hangupDue(1100));       // wait briefly for +CLIP
  t.onClip("+8801712345678", 1050);
  CHECK(t.hangupDue(1060));
  CHECK(t.finish(1100, n, sizeof n) && !strcmp(n, "+8801712345678"));  // new call
  CHECK(!t.pending());
  t.onRing(4000);                                  // late RING of the same call
  CHECK(t.hangupDue(4000 + sms::CallTracker::CLIP_WAIT_MS));
  CHECK(!t.finish(4700, n, sizeof n));             // merged: not recorded again
  t.onRing(40000);                                 // new call, withheld number
  CHECK(!t.hangupDue(40100) && t.hangupDue(40000 + sms::CallTracker::CLIP_WAIT_MS));
  CHECK(t.finish(40700, n, sizeof n) && !strcmp(n, ""));
  // millis() wrap: a RING just before and the deadline just after the wrap
  sms::CallTracker w;
  w.onRing(0xFFFFFF00u);
  CHECK(w.hangupDue(0xFFFFFF00u + sms::CallTracker::CLIP_WAIT_MS));
}

static void privacyLines() {
  CHECK(privacy::personalAtLine("+CMGR: 0,,25"));
  CHECK(privacy::personalAtLine("<< +CLIP: \"+8801712345678\",145"));
  CHECK(privacy::personalAtLine("+CMT: ,25"));
  CHECK(privacy::personalAtLine(">> AT+CUSD=1,\"002A0032003400370023\",15"));  // USSD code / PIN reply
  CHECK(privacy::personalAtLine("+CUSD: 1,\"0031002E\",72"));
  CHECK(privacy::personalAtLine(VECS[0].pdu));
  CHECK(!privacy::personalAtLine("+CMTI: \"SM\",3"));   // index only
  CHECK(!privacy::personalAtLine("RING"));
  CHECK(!privacy::personalAtLine("OK"));
  CHECK(!privacy::personalAtLine("860710056682423"));  // IMEI: 15 digits, not a PDU
  CHECK(!privacy::personalAtLine(nullptr));
}

static void priority() {
  CHECK(offline_logic::isPriority("e2e/sms"));
  CHECK(offline_logic::isPriority("e2e/call"));
  CHECK(offline_logic::isPriority("e2e/ussd"));
  CHECK(!offline_logic::isPriority("e2e/loc"));
}

int main() {
  vectors();
  malformed();
  json();
  clip();
  indices();
  calls();
  privacyLines();
  priority();
  printf("sms_host: %d passed, %d failed\n", s_pass, s_fail);
  return s_fail ? 1 : 0;
}
