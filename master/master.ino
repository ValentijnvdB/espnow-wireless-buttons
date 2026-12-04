// ESP-NOW wireless buttons - MASTER (receiver)
//
// Radio bridge between the clickers (controllers) and the PC bridge program.
//  - Broadcasts a time beacon every second (controllers synchronise to it).
//  - Receives presses and hellos from controllers, keeps them in a queue and prints them
//    as JSON lines on USB serial until the bridge acknowledges them.
//  - Acknowledges every press to the controller, so the controller can stop resending it.
//  - Reads JSON commands from USB serial and forwards LED colours to the controllers.
//
// Serial: 115200 baud, one JSON object per line. See README.md for the full protocol.
//   out: ready, time, press, hello, warn, ok, err
//   in:  ack, led, time
//
// Board: LOLIN C3 Pico, Tools > USB CDC On Boot = Enabled.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_timer.h>

// When does the master acknowledge a press to the controller?
//  1: only after the bridge has acknowledged it. Nothing is lost if the master restarts or
//     the bridge is down: the controller keeps the press and keeps resending it.
//  0: as soon as the press is in the master's own queue. Faster LED feedback, but presses
//     that the bridge has not acknowledged yet are lost when the master restarts.
#define ACK_AFTER_BRIDGE 1

// #define DEBUG_RX_LED   // uncomment: red flash on every received press

const uint16_t FW_VERSION = 2;

// ---- radio packets (identical in controller.ino) ----
enum : uint8_t { PKT_BEACON = 1, PKT_PRESS = 2, PKT_HELLO = 3, PKT_CMD = 4, PKT_ACK = 5 };
struct __attribute__((packed)) Beacon { uint8_t type; uint32_t seq; uint32_t boot; int64_t t; };
struct __attribute__((packed)) Press {
  uint8_t type; uint8_t btn; uint8_t stale; uint16_t fw;
  uint32_t boot;    // controller boot id
  uint32_t seq;     // press number since controller boot (0, 1, 2, ...)
  uint32_t mboot;   // master boot id the timestamp refers to
  int64_t t;        // press time in master time (us)
};
struct __attribute__((packed)) Hello  { uint8_t type; uint16_t fw; uint32_t boot; };
struct __attribute__((packed)) Cmd    { uint8_t type; uint8_t target[6]; uint8_t r, g, b; };
struct __attribute__((packed)) Ack    { uint8_t type; uint8_t target[6]; uint32_t boot; uint32_t seq; };

uint8_t broadcastAddr[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint32_t beaconSeq = 0;
uint32_t bootId;                       // random per power-up: tells controllers and bridge the time base restarted
unsigned long lastBeacon = 0;

// ---- queue between the WiFi receive callback and loop() ----
struct Rx { uint8_t mac[6]; uint8_t kind; union { Press p; Hello h; }; };
const int RQN = 128;
Rx rq[RQN];
volatile uint8_t rqHead = 0, rqTail = 0;

// ---- controllers seen, for duplicate filtering ----
// Controllers send one press at a time and only move on after the ACK, so per controller
// boot the sequence numbers only go up. Anything at or below lastSeq is a resent copy.
struct Known { uint8_t mac[6]; uint32_t boot; uint32_t lastSeq; bool hasSeq; bool used; uint32_t lastSeen; };
const int MAXC = 256;
Known known[MAXC];

// ---- outgoing queue to the bridge (USB) ----
// Every press and hello gets a line id and stays here until the bridge sends {"t":"ack"}.
// Unacknowledged lines are printed again every RESEND_MS.
struct Out {
  uint32_t id; uint8_t kind; uint8_t mac[6];
  union { Press p; Hello h; };
  bool acked; bool sent; uint32_t sentAt;
};
const int OQN = 512;
const uint32_t RESEND_MS = 1000;
Out oq[OQN];
int oqTail = 0, oqCount = 0;           // oldest entry, number of entries (acked ones included until trimmed)
uint32_t nextLineId = 1;
int resendPos = 0;                     // round-robin position for resending

char line[160];                        // incoming command line
uint8_t lineLen = 0;
char out[200];                         // outgoing line

// ---- onboard RGB LED (WS2812 on GPIO 7) ----
const int LED_PIN = 7;
const int FLASH_MS = 80;
uint32_t ledOffAt = 0;
void ledBase() { rgbLedWrite(LED_PIN, 0, 10, 0); }                  // green
void ledFlash(uint8_t r, uint8_t g, uint8_t b) {
  rgbLedWrite(LED_PIN, r, g, b);
  ledOffAt = millis() + FLASH_MS;
}
void ledUpdate() {
  if (ledOffAt && (int32_t)(millis() - ledOffAt) >= 0) { ledBase(); ledOffAt = 0; }
}

// ---- serial output ----
// Write a whole line or nothing: a line cut in half would corrupt the next one for the bridge.
// Serial never blocks (no bridge = no reader), so a line that does not fit is skipped.
// Queued lines are resent later; other lines (time, ok, warn) are simply lost.
bool emit(const char *s) {
  size_t n = strlen(s);
  if ((size_t)Serial.availableForWrite() < n + 1) return false;
  Serial.write((const uint8_t *)s, n);
  Serial.write('\n');
  return true;
}

void macStr(const uint8_t *m, char *s) {
  sprintf(s, "%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
}

// ---- radio ----
void sendAck(const uint8_t *mac, uint32_t boot, uint32_t seq) {
  Ack a;
  a.type = PKT_ACK;
  memcpy(a.target, mac, 6);
  a.boot = boot;
  a.seq = seq;
  esp_now_send(broadcastAddr, (uint8_t *)&a, sizeof(a));   // if it is lost the controller resends, and is acked again
}

// Commands are broadcast with the target MAC inside the packet (ESP-NOW has a limited
// number of unicast peers, a broadcast works for any number of controllers).
void sendColor(const uint8_t *mac, int r, int g, int b) {
  Cmd c;
  c.type = PKT_CMD;
  memcpy(c.target, mac, 6);
  c.r = constrain(r, 0, 255);
  c.g = constrain(g, 0, 255);
  c.b = constrain(b, 0, 255);
  for (int i = 0; i < 3; i++) {                     // sent 3x: broadcasts have no acknowledgement
    esp_now_send(broadcastAddr, (uint8_t *)&c, sizeof(c));
    delay(6);
  }
}

// WiFi task: only copy the packet into the queue, do the work in loop()
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  uint8_t kind;
  if (len == sizeof(Press) && data[0] == PKT_PRESS) kind = PKT_PRESS;
  else if (len == sizeof(Hello) && data[0] == PKT_HELLO) kind = PKT_HELLO;
  else return;
  uint8_t next = (rqHead + 1) % RQN;
  if (next == rqTail) return;                       // queue full: not acked, so the controller resends
  memcpy(rq[rqHead].mac, info->src_addr, 6);
  rq[rqHead].kind = kind;
  memcpy(&rq[rqHead].p, data, len);
  rqHead = next;
}

// ---- controller table ----
// Returns the entry for this MAC. When the table is full, the controller that was seen
// longest ago is replaced and a warning goes to the bridge. That loses only its duplicate
// filter state; the bridge/server also filter duplicates on mac + boot + seq.
Known *lookup(const uint8_t *mac) {
  Known *oldest = nullptr;
  for (int i = 0; i < MAXC; i++) {
    if (known[i].used && memcmp(known[i].mac, mac, 6) == 0) return &known[i];
  }
  for (int i = 0; i < MAXC; i++) {
    if (!known[i].used) { oldest = &known[i]; break; }
    if (!oldest || (int32_t)(known[i].lastSeen - oldest->lastSeen) < 0) oldest = &known[i];
  }
  if (oldest->used) {
    char a[18], b[18];
    macStr(mac, a);
    macStr(oldest->mac, b);
    snprintf(out, sizeof(out), "{\"t\":\"warn\",\"code\":\"clicker_table_full\",\"max\":%d,\"mac\":\"%s\",\"replaced\":\"%s\"}",
             MAXC, a, b);
    emit(out);
  }
  memset(oldest, 0, sizeof(Known));
  oldest->used = true;
  memcpy(oldest->mac, mac, 6);
  return oldest;
}

// ---- outgoing queue ----
Out *oqFind(const uint8_t *mac, uint32_t boot, uint32_t seq) {
  for (int i = 0; i < oqCount; i++) {
    Out &o = oq[(oqTail + i) % OQN];
    if (!o.acked && o.kind == PKT_PRESS && o.p.boot == boot && o.p.seq == seq && memcmp(o.mac, mac, 6) == 0)
      return &o;
  }
  return nullptr;
}

Out *oqPush(const Rx &r) {
  if (oqCount == OQN) return nullptr;               // full: caller does not ack, controller keeps the press
  Out &o = oq[(oqTail + oqCount) % OQN];
  oqCount++;
  o.id = nextLineId++;
  o.kind = r.kind;
  memcpy(o.mac, r.mac, 6);
  if (r.kind == PKT_PRESS) o.p = r.p; else o.h = r.h;
  o.acked = false;
  o.sent = false;
  o.sentAt = 0;
  return &o;
}

void oqTrim() {                                     // drop acknowledged entries from the old end
  while (oqCount && oq[oqTail].acked) { oqTail = (oqTail + 1) % OQN; oqCount--; }
}

bool printOut(Out &o) {
  char m[18];
  macStr(o.mac, m);
  if (o.kind == PKT_PRESS)
    snprintf(out, sizeof(out),
             "{\"t\":\"press\",\"mboot\":%lu,\"id\":%lu,\"mac\":\"%s\",\"boot\":%lu,\"seq\":%lu,\"btn\":%u,\"ts\":%lld,\"stale\":%u,\"fw\":%u}",
             (unsigned long)bootId, (unsigned long)o.id, m, (unsigned long)o.p.boot, (unsigned long)o.p.seq,
             o.p.btn, (long long)o.p.t, o.p.stale, o.p.fw);
  else
    snprintf(out, sizeof(out), "{\"t\":\"hello\",\"mboot\":%lu,\"id\":%lu,\"mac\":\"%s\",\"boot\":%lu,\"fw\":%u}",
             (unsigned long)bootId, (unsigned long)o.id, m, (unsigned long)o.h.boot, o.h.fw);
  if (!emit(out)) return false;
  o.sent = true;
  o.sentAt = millis();
  return true;
}

// Print new lines first, then resend old unacknowledged ones. Stops as soon as the
// serial buffer is full, so loop() never waits for USB.
void oqService() {
  for (int i = 0; i < oqCount; i++) {
    Out &o = oq[(oqTail + i) % OQN];
    if (!o.acked && !o.sent && !printOut(o)) return;
  }
  for (int n = 0; n < oqCount; n++) {
    if (resendPos >= oqCount) resendPos = 0;
    Out &o = oq[(oqTail + resendPos) % OQN];
    if (!o.acked && o.sent && millis() - o.sentAt >= RESEND_MS && !printOut(o)) return;
    resendPos++;
  }
}

void bridgeAck(uint32_t id) {
  for (int i = 0; i < oqCount; i++) {
    Out &o = oq[(oqTail + i) % OQN];
    if (o.id != id || o.acked) continue;
    o.acked = true;
#if ACK_AFTER_BRIDGE
    if (o.kind == PKT_PRESS) sendAck(o.mac, o.p.boot, o.p.seq);
#endif
    break;
  }
  oqTrim();
}

// ---- incoming radio packets ----
void handlePress(const Rx &r) {
  if (r.p.mboot != bootId) return;                  // timestamp in an old master time base: ignore, the
                                                    // controller resends after it has seen our beacon
  if (oqFind(r.mac, r.p.boot, r.p.seq)) {           // copy of a press still waiting for the bridge
#if !ACK_AFTER_BRIDGE
    sendAck(r.mac, r.p.boot, r.p.seq);
#endif
    return;
  }
  Known *k = lookup(r.mac);
  k->lastSeen = millis();
  if (k->boot != r.p.boot) { k->boot = r.p.boot; k->hasSeq = false; }   // controller restarted
  if (k->hasSeq && r.p.seq <= k->lastSeq) {         // copy of a press the bridge already has
    sendAck(r.mac, r.p.boot, r.p.seq);
    return;
  }
  if (!oqPush(r)) return;                           // queue full: no ack, the controller keeps it
  k->lastSeq = r.p.seq;
  k->hasSeq = true;
#if !ACK_AFTER_BRIDGE
  sendAck(r.mac, r.p.boot, r.p.seq);
#endif
#ifdef DEBUG_RX_LED
  ledFlash(60, 0, 0);                               // red: press received
#endif
}

void handleHello(const Rx &r) {
  Known *k = lookup(r.mac);
  k->lastSeen = millis();
  if (k->boot != r.h.boot) { k->boot = r.h.boot; k->hasSeq = false; }
  oqPush(r);                                        // queue full: hello is lost (only informative)
}

// ---- incoming serial commands (flat JSON objects) ----
// Minimal parser, enough for the commands below: finds "key": and reads the value after it.
const char *jsonFind(const char *s, const char *key) {
  char pat[24];
  snprintf(pat, sizeof(pat), "\"%s\"", key);
  const char *p = strstr(s, pat);
  if (!p) return nullptr;
  p += strlen(pat);
  while (*p == ' ') p++;
  if (*p != ':') return nullptr;
  p++;
  while (*p == ' ') p++;
  return p;
}
bool jsonInt(const char *s, const char *key, long long *v) {
  const char *p = jsonFind(s, key);
  if (!p) return false;
  char *end;
  *v = strtoll(p, &end, 10);
  return end != p;
}
bool jsonStr(const char *s, const char *key, char *v, size_t n) {
  const char *p = jsonFind(s, key);
  if (!p || *p != '"') return false;
  p++;
  size_t i = 0;
  while (*p && *p != '"' && i < n - 1) v[i++] = *p++;
  v[i] = 0;
  return *p == '"';
}

void reply(bool ok, const char *msg) {
  if (ok) emit("{\"t\":\"ok\"}");
  else { snprintf(out, sizeof(out), "{\"t\":\"err\",\"msg\":\"%s\"}", msg); emit(out); }
}

void printTime(bool hasQ, long long q) {
  if (hasQ)
    snprintf(out, sizeof(out), "{\"t\":\"time\",\"mboot\":%lu,\"ts\":%lld,\"q\":%lld}",
             (unsigned long)bootId, (long long)esp_timer_get_time(), q);
  else
    snprintf(out, sizeof(out), "{\"t\":\"time\",\"mboot\":%lu,\"ts\":%lld}",
             (unsigned long)bootId, (long long)esp_timer_get_time());
  emit(out);
}

void handleLine(const char *s) {
  char t[12];
  if (!jsonStr(s, "t", t, sizeof(t))) { reply(false, "bad json"); return; }

  if (strcmp(t, "ack") == 0) {                      // {"t":"ack","mboot":n,"id":n}
    long long mb, id;
    if (!jsonInt(s, "mboot", &mb) || !jsonInt(s, "id", &id)) { reply(false, "ack needs mboot and id"); return; }
    if ((uint32_t)mb == bootId) bridgeAck((uint32_t)id);   // ack for a line from before a restart: ignore
    return;                                         // no reply: acks are frequent
  }

  if (strcmp(t, "led") == 0) {                      // {"t":"led","mac":"AA:..:FF"|"ALL","r":n,"g":n,"b":n}
    char m[20];
    long long r, g, b;
    if (!jsonStr(s, "mac", m, sizeof(m)) || !jsonInt(s, "r", &r) || !jsonInt(s, "g", &g) || !jsonInt(s, "b", &b)) {
      reply(false, "led needs mac, r, g, b");
      return;
    }
    uint8_t mac[6];
    unsigned v[6];
    if (strcmp(m, "ALL") == 0) memcpy(mac, broadcastAddr, 6);
    else if (sscanf(m, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6)
      for (int i = 0; i < 6; i++) mac[i] = v[i];
    else { reply(false, "bad mac"); return; }
    sendColor(mac, r, g, b);
    reply(true, nullptr);
    return;
  }

  if (strcmp(t, "time") == 0) {                     // {"t":"time","q":n}: reply with the master time now
    long long q;
    bool hasQ = jsonInt(s, "q", &q);
    printTime(hasQ, q);
    return;
  }

  reply(false, "unknown command");
}

void setup() {
  Serial.setTxBufferSize(4096);                     // room for many lines while the bridge catches up
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);                         // printing must never block when no bridge is reading
  WiFi.mode(WIFI_STA);
  bootId = esp_random();
  if (esp_now_init() != ESP_OK) {
    emit("{\"t\":\"err\",\"msg\":\"ESP-NOW init failed\"}");
    return;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastAddr, 6);
  esp_now_add_peer(&peer);
  esp_now_register_recv_cb(onRecv);
  ledBase();
  snprintf(out, sizeof(out), "{\"t\":\"ready\",\"mboot\":%lu,\"fw\":%u,\"ack_after_bridge\":%d}",
           (unsigned long)bootId, FW_VERSION, ACK_AFTER_BRIDGE);
  emit(out);
}

void loop() {
  if (millis() - lastBeacon >= 1000) {              // time beacon, once per second
    lastBeacon = millis();
    Beacon b = { PKT_BEACON, beaconSeq++, bootId, esp_timer_get_time() };
    esp_now_send(broadcastAddr, (uint8_t *)&b, sizeof(b));
    printTime(false, 0);                            // lets the bridge follow the master clock and see restarts
    ledFlash(0, 0, 60);                             // blue: beacon sent
  }

  while (rqTail != rqHead) {
    Rx r = rq[rqTail];
    rqTail = (rqTail + 1) % RQN;
    if (r.kind == PKT_PRESS) handlePress(r);
    else handleHello(r);
  }

  while (Serial.available()) {                      // command line from the bridge
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      line[lineLen] = 0;
      if (lineLen) handleLine(line);
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = ch;
    }
  }

  oqService();
  ledUpdate();
}
