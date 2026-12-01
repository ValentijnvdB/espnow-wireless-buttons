// ESP-NOW wireless buttons - CONTROLLER
//
// All controllers run identical firmware. A controller is identified by its MAC address.
//  - Listens to the master's time beacons and estimates the master clock (offset + drift).
//  - On a button press, timestamps it in an interrupt, converts it to master time and
//    broadcasts it (3 copies with the same id, the master drops the duplicates).
//  - Announces itself with a HELLO after boot / after a master restart.
//  - Accepts LED colour commands from the master.
//
// LED:  green (or the colour set by the master) = synchronised
//       orange = no or outdated synchronisation (presses are flagged stale=1)
//       short blue flash = press sent
//
// Wiring: each button between a GPIO and GND (internal pull-up, press = LOW).
// Board: LOLIN C3 Pico, Tools > USB CDC On Boot = Enabled.

#include <WiFi.h>
#include <esp_now.h>
#include <esp_timer.h>

// #define DEBUG_RX_LED   // uncomment: red flash on every received beacon
// #define DEBUG_SYNC     // uncomment: print sync details for every beacon

enum : uint8_t { PKT_BEACON = 1, PKT_PRESS = 2, PKT_HELLO = 3, PKT_CMD = 4 };
struct Beacon { uint8_t type; uint32_t seq; uint32_t boot; int64_t t; };
struct Press  { uint8_t type; uint8_t pin; uint8_t stale; uint16_t id; int64_t t; };
struct Hello  { uint8_t type; };
struct Cmd    { uint8_t type; uint8_t target[6]; uint8_t r, g, b; };

const int pins[] = {0, 1, 2, 4, 5, 6};
const int N = sizeof(pins) / sizeof(pins[0]);
uint8_t broadcastAddr[] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
uint8_t myMac[6];

// ---- clock synchronisation ----
// Beacon jitter is one-sided (beacons arrive late, never early), so the mean is useless.
// Instead a line (offset + drift) is fitted through the "best" beacons of the last 60 s.
const int WN = 64;
const int64_t WINDOW_US = 60000000;     // 60 s window
const int64_t STALE_US  = 20000000;     // 20 s without beacon = unsure
const int MIN_SAMPLES   = 5;            // fewer valid beacons = unsure
int64_t winT[WN], winOff[WN];           // local receive time, offset (master - local)
int winIdx = 0, winCount = 0;
uint32_t curBoot = 0;
int64_t anchorOff = 0, anchorT = 0, lastBeaconT = 0;
double estSlope = 0;                    // offset change per us (used by loop)
double slopeVal = 0;                    // last good slope (only used in onRecv)
bool slopeKnown = false;
bool slopeOk = false;                   // handed over to loop
int nValid = 0;
bool haveEst = false;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool gotBeacon = false;
bool stale = true;
#ifdef DEBUG_SYNC
volatile int64_t dbgLate = 0;
volatile uint32_t dbgSeq = 0;
#endif

// ---- hello and colour ----
volatile bool helloPending = false;
volatile uint32_t helloAt = 0;
volatile uint8_t cR = 0, cG = 10, cB = 0;   // base colour (default green)
volatile bool colorNew = false;

// ---- buttons ----
const int64_t DEBOUNCE_US = 30000;      // 30 ms
volatile int64_t lastEdge[N];
struct Ev { uint8_t pin; int64_t t; };
const int QN = 16;
volatile Ev q[QN];
volatile uint8_t qHead = 0, qTail = 0;
uint16_t pressId = 0;
Press pend;                             // press currently being repeated
int pendLeft = 0;
uint32_t pendAt = 0;

// ---- onboard RGB LED (WS2812 on GPIO 7) ----
const int LED_PIN = 7;
const int FLASH_MS = 80;
uint32_t ledOffAt = 0;
void ledBase() {
  if (stale) neopixelWrite(LED_PIN, 20, 8, 0);   // orange: no/outdated sync
  else       neopixelWrite(LED_PIN, cR, cG, cB); // configured colour (default green)
}
void ledFlash(uint8_t r, uint8_t g, uint8_t b) {
  neopixelWrite(LED_PIN, r, g, b);
  ledOffAt = millis() + FLASH_MS;
}
void ledUpdate() {
  if (ledOffAt && (int32_t)(millis() - ledOffAt) >= 0) { ledBase(); ledOffAt = 0; }
}

bool isStale() {
  portENTER_CRITICAL(&mux);
  bool h = haveEst && slopeOk;
  int64_t lb = lastBeaconT;
  int n = nValid;
  portEXIT_CRITICAL(&mux);
  return !h || n < MIN_SAMPLES || (esp_timer_get_time() - lb) > STALE_US;
}

// Button interrupt: timestamp immediately, do everything else in loop()
void IRAM_ATTR onButton(void *arg) {
  int idx = (int)(intptr_t)arg;
  int64_t t = esp_timer_get_time();
  if (t - lastEdge[idx] < DEBOUNCE_US) return;   // ignore contact bounce
  lastEdge[idx] = t;
  uint8_t next = (qHead + 1) % QN;
  if (next == qTail) return;                     // queue full
  q[qHead].pin = pins[idx];
  q[qHead].t = t;
  qHead = next;
}

void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len) {
  int64_t now = esp_timer_get_time();            // capture the receive time as early as possible

  if (len == sizeof(Cmd) && data[0] == PKT_CMD) {     // colour command
    Cmd c;
    memcpy(&c, data, sizeof(c));
    if (memcmp(c.target, myMac, 6) == 0 || memcmp(c.target, broadcastAddr, 6) == 0) {
      cR = c.r; cG = c.g; cB = c.b;
      colorNew = true;
    }
    return;
  }

  if (len != sizeof(Beacon) || data[0] != PKT_BEACON) return;
  Beacon b;
  memcpy(&b, data, sizeof(b));

  if (b.boot != curBoot) {                       // first beacon, or master restarted: old time base is invalid
    curBoot = b.boot;
    winCount = 0;
    winIdx = 0;
    slopeVal = 0;
    slopeKnown = false;
    helloAt = millis() + 50 + (esp_random() % 1950);   // announce after a random delay (avoids collisions)
    helloPending = true;
  }

  int64_t off = b.t - now;                       // master time minus own time
  winT[winIdx] = now;
  winOff[winIdx] = off;
  winIdx = (winIdx + 1) % WN;
  if (winCount < WN) winCount++;

  bool keep[WN];
  double res[WN];
  int valid = 0;
  for (int i = 0; i < winCount; i++) {
    keep[i] = (now - winT[i]) <= WINDOW_US;
    if (keep[i]) valid++;
  }

  bool fitDone = false;
  double fitC = 0;                               // fitted offset at "now", relative to off

  if (valid >= 15) {
    // first selection: only beacons near the top (the least late ones)
    double s0 = slopeKnown ? slopeVal : 0, rmax = -1e18;
    for (int i = 0; i < winCount; i++) if (keep[i]) {
      res[i] = (double)(winOff[i] - off) + s0 * (double)(now - winT[i]);
      if (res[i] > rmax) rmax = res[i];
    }
    for (int i = 0; i < winCount; i++) if (keep[i]) keep[i] = res[i] >= rmax - 500.0;

    // fit a line through the good points, filtering stricter every pass
    for (int pass = 0; pass < 3; pass++) {
      double sx = 0, sy = 0, sxx = 0, sxy = 0, xmin = 0;
      int n = 0;
      for (int i = 0; i < winCount; i++) if (keep[i]) {
        double x = (double)(winT[i] - now) / 1e6;       // seconds
        double y = (double)(winOff[i] - off);           // us
        sx += x; sy += y; sxx += x * x; sxy += x * y; n++;
        if (x < xmin) xmin = x;
      }
      double den = n * sxx - sx * sx;
      if (n < 5 || xmin > -8.0 || den < 1e-6) break;    // too few points or too short a time span
      double a = (n * sxy - sx * sy) / den;             // us per s
      double c = (sy - a * sx) / n;
      double s = a * 1e-6;
      if (s > 100e-6) s = 100e-6;                       // limit drift to 100 ppm
      if (s < -100e-6) s = -100e-6;
      slopeVal = s;
      slopeKnown = true;
      fitC = c;
      fitDone = true;

      double rm = -1e18;
      for (int i = 0; i < winCount; i++) if (keep[i]) {
        double x = (double)(winT[i] - now) / 1e6;
        res[i] = (double)(winOff[i] - off) - (c + a * x);
        if (res[i] > rm) rm = res[i];
      }
      for (int i = 0; i < winCount; i++) if (keep[i]) keep[i] = res[i] >= rm - 150.0;
    }
  }

  double slope = slopeKnown ? slopeVal : 0;
  int64_t best;
  if (fitDone) {
    best = off + (int64_t)fitC;                  // intercept of the line: average of many good beacons
  } else {                                       // no line yet: best single beacon
    best = INT64_MIN;
    for (int i = 0; i < winCount; i++) {
      if (now - winT[i] > WINDOW_US) continue;
      int64_t v = winOff[i] + (int64_t)(slope * (double)(now - winT[i]));
      if (v > best) best = v;
    }
  }

  portENTER_CRITICAL(&mux);
  anchorOff = best;
  anchorT = now;
  estSlope = slope;
  lastBeaconT = now;
  nValid = valid;
  haveEst = true;
  slopeOk = slopeKnown;
  portEXIT_CRITICAL(&mux);
#ifdef DEBUG_SYNC
  dbgLate = best - off;
  dbgSeq = b.seq;
#endif
  gotBeacon = true;
}

void setup() {
  Serial.begin(115200);
  Serial.setTxTimeoutMs(0);                      // printing must never block when no monitor is open
  WiFi.mode(WIFI_STA);
  WiFi.macAddress(myMac);
  if (esp_now_init() != ESP_OK) {
    Serial.println("ESP-NOW init failed");
    return;
  }
  esp_now_peer_info_t peer = {};
  memcpy(peer.peer_addr, broadcastAddr, 6);
  esp_now_add_peer(&peer);
  esp_now_register_recv_cb(onRecv);

  for (int i = 0; i < N; i++) {
    pinMode(pins[i], INPUT_PULLUP);
    lastEdge[i] = -DEBOUNCE_US;
    attachInterruptArg(pins[i], onButton, (void *)(intptr_t)i, FALLING);
  }
  ledBase();
  Serial.print("Controller ready. MAC: ");
  Serial.println(WiFi.macAddress());
}

void loop() {
  bool s = isStale();
  if (s != stale) { stale = s; if (!ledOffAt) ledBase(); }

  if (colorNew) {                                // new colour received
    colorNew = false;
    if (!ledOffAt) ledBase();
  }

  if (helloPending && (int32_t)(millis() - helloAt) >= 0) {
    helloPending = false;
    Hello h = { PKT_HELLO };
    esp_now_send(broadcastAddr, (uint8_t *)&h, sizeof(h));
  }

  if (gotBeacon) {
    gotBeacon = false;
#ifdef DEBUG_SYNC
    Serial.printf("sync seq=%lu late=%lld us slope=%.1f us/s n=%d\n",
                  (unsigned long)dbgSeq, (long long)dbgLate, estSlope * 1e6, nValid);
#endif
#ifdef DEBUG_RX_LED
    ledFlash(60, 0, 0);                                       // red: beacon received
#endif
  }

  if (pendLeft > 0 && (int32_t)(millis() - pendAt) >= 0) {    // repeat copies of a press
    esp_now_send(broadcastAddr, (uint8_t *)&pend, sizeof(pend));
    pendLeft--;
    pendAt = millis() + random(4, 13);                        // random gap against collisions
  }

  if (pendLeft == 0 && qTail != qHead) {
    uint8_t pin = q[qTail].pin;
    int64_t tLocal = q[qTail].t;
    qTail = (qTail + 1) % QN;

    int64_t aOff, aT;
    double sl;
    bool have;
    portENTER_CRITICAL(&mux);
    aOff = anchorOff;
    aT = anchorT;
    sl = estSlope;
    have = haveEst;
    portEXIT_CRITICAL(&mux);

    if (!have) {
      Serial.println("No sync: button ignored");
    } else {
      // press time in master time = local time + offset, drift-corrected to the moment of the press
      int64_t tMaster = tLocal + aOff + (int64_t)(sl * (double)(tLocal - aT));
      pend = Press{ PKT_PRESS, pin, (uint8_t)(stale ? 1 : 0), pressId++, tMaster };
      esp_now_send(broadcastAddr, (uint8_t *)&pend, sizeof(pend));
      pendLeft = 2;
      pendAt = millis() + random(4, 13);
      ledFlash(0, 0, 60);                                      // blue: sent
      Serial.printf("GPIO %u -> master time %lld us%s  (queue %lld ms)\n", pin, (long long)tMaster,
                    stale ? " [unsure]" : "", (long long)((esp_timer_get_time() - tLocal) / 1000));
    }
  }

  ledUpdate();
}
