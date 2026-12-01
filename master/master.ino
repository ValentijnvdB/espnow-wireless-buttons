// ESP-NOW wireless buttons - MASTER
//
// Radio bridge between the controllers and the PC.
//  - Broadcasts a time beacon every second (controllers synchronise to it).
//  - Receives button presses and hello messages from controllers and prints them
//    as plain text lines on USB serial.
//  - Reads simple text commands from USB serial and forwards them to the controllers.
//
// Serial output (115200 baud, one message per line):
//   PRESS <MAC> gpio=<n> t=<master time in us> stale=<0|1> [dt_prev=<us>]
//   HELLO <MAC>
//   OK / ERR              (reply to a command)
//
// Serial commands (end the line with a newline):
//   color <MAC> <r> <g> <b>     set the LED colour of one controller (0-255 each)
//   color ALL <r> <g> <b>       set the LED colour of all controllers
//
// Board: LOLIN C3 Pico, Tools > USB CDC On Boot = Enabled.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_timer.h>

// #define DEBUG_RX_LED   // uncomment: red flash on every received press

enum : uint8_t { PKT_BEACON = 1, PKT_PRESS = 2, PKT_HELLO = 3, PKT_CMD = 4 };
struct Beacon { uint8_t type; uint32_t seq; uint32_t boot; int64_t t; };
struct Press  { uint8_t type; uint8_t pin; uint8_t stale; uint16_t id; int64_t t; };
struct Hello  { uint8_t type; };
struct Cmd    { uint8_t type; uint8_t target[6]; uint8_t r, g, b; };

uint8_t broadcastAddr[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint32_t seq = 0;
uint32_t bootId;                       // random per power-up: tells controllers the time base restarted
unsigned long lastBeacon = 0;

// Queue between the WiFi receive callback and loop()
struct Rx { uint8_t mac[6]; uint8_t kind; Press p; };
const int QN = 128;
Rx rq[QN];
volatile uint8_t qHead = 0, qTail = 0;

// Last press id per controller, used to drop the repeated copies of a press
struct Known { uint8_t mac[6]; uint16_t lastId; bool seen; bool used; };
const int MAXC = 64;
Known known[MAXC];

// Previous press, used to print the time difference between two controllers
uint8_t prevMac[6];
bool havePrev = false;
int64_t prevT = 0;

char line[64];
uint8_t lineLen = 0;

// ---- onboard RGB LED (WS2812 on GPIO 7) ----
const int LED_PIN = 7;
const int FLASH_MS = 80;
uint32_t ledOffAt = 0;
void ledBase() { neopixelWrite(LED_PIN, 0, 10, 0); }                  // green
void ledFlash(uint8_t r, uint8_t g, uint8_t b) {
  neopixelWrite(LED_PIN, r, g, b);
  ledOffAt = millis() + FLASH_MS;
}
void ledUpdate() {
  if (ledOffAt && (int32_t)(millis() - ledOffAt) >= 0) { ledBase(); ledOffAt = 0; }
}

Known *lookup(const uint8_t *mac) {
  for (int i = 0; i < MAXC; i++)
    if (known[i].used && memcmp(known[i].mac, mac, 6) == 0) return &known[i];
  for (int i = 0; i < MAXC; i++)
    if (!known[i].used) {
      known[i].used = true;
      known[i].seen = false;
      memcpy(known[i].mac, mac, 6);
      return &known[i];
    }
  return nullptr;                                   // table full
}

// WiFi task: only copy the packet into the queue, do the work in loop()
void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  uint8_t kind;
  if (len == sizeof(Press) && data[0] == PKT_PRESS) kind = PKT_PRESS;
  else if (len == sizeof(Hello) && data[0] == PKT_HELLO) kind = PKT_HELLO;
  else return;
  uint8_t next = (qHead + 1) % QN;
  if (next == qTail) return;                        // queue full
  memcpy(rq[qHead].mac, info->src_addr, 6);
  rq[qHead].kind = kind;
  if (kind == PKT_PRESS) memcpy(&rq[qHead].p, data, sizeof(Press));
  qHead = next;
}

void handlePress(const Rx &r) {
  Known *k = lookup(r.mac);
  if (!k) return;
  if (k->seen && k->lastId == r.p.id) return;       // ignore repeated copy
  k->seen = true;
  k->lastId = r.p.id;

  Serial.printf("PRESS %02X:%02X:%02X:%02X:%02X:%02X gpio=%u t=%lld stale=%u",
                r.mac[0], r.mac[1], r.mac[2], r.mac[3], r.mac[4], r.mac[5],
                r.p.pin, (long long)r.p.t, r.p.stale);
  if (havePrev && memcmp(prevMac, r.mac, 6) != 0)
    Serial.printf(" dt_prev=%+lld", (long long)(r.p.t - prevT));
  Serial.println();

  memcpy(prevMac, r.mac, 6);
  havePrev = true;
  prevT = r.p.t;
#ifdef DEBUG_RX_LED
  ledFlash(60, 0, 0);                               // red: press received
#endif
}

void handleHello(const Rx &r) {
  Known *k = lookup(r.mac);
  if (k) k->seen = false;                           // controller restarted: its press id counter reset
  Serial.printf("HELLO %02X:%02X:%02X:%02X:%02X:%02X\n",
                r.mac[0], r.mac[1], r.mac[2], r.mac[3], r.mac[4], r.mac[5]);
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

void handleLine(char *s) {
  unsigned m[6];
  int r, g, b;
  if (sscanf(s, "color %x:%x:%x:%x:%x:%x %d %d %d",
             &m[0], &m[1], &m[2], &m[3], &m[4], &m[5], &r, &g, &b) == 9) {
    uint8_t mac[6];
    for (int i = 0; i < 6; i++) mac[i] = m[i];
    sendColor(mac, r, g, b);
    Serial.println("OK");
  } else if (sscanf(s, "color ALL %d %d %d", &r, &g, &b) == 3) {
    sendColor(broadcastAddr, r, g, b);
    Serial.println("OK");
  } else {
    Serial.println("ERR");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);                         // printing must never block when no monitor is open
  WiFi.mode(WIFI_STA);
  bootId = esp_random();
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastAddr, 6);
  esp_now_add_peer(&peer);
  esp_now_register_recv_cb(onRecv);
  ledBase();
  Serial.println("Master ready.");
}

void loop() {
  if (millis() - lastBeacon >= 1000) {              // time beacon, once per second
    lastBeacon = millis();
    Beacon b = { PKT_BEACON, seq++, bootId, esp_timer_get_time() };
    esp_now_send(broadcastAddr, (uint8_t *)&b, sizeof(b));
    ledFlash(0, 0, 60);                             // blue: beacon sent
  }

  while (qTail != qHead) {
    Rx r = rq[qTail];
    qTail = (qTail + 1) % QN;
    if (r.kind == PKT_PRESS) handlePress(r);
    else handleHello(r);
  }

  while (Serial.available()) {                      // command line from the PC
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      line[lineLen] = 0;
      if (lineLen) handleLine(line);
      lineLen = 0;
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = ch;
    }
  }

  ledUpdate();
}
