// Wi-Fi radar: senses movement in a room through the Wi-Fi links between the CoreS3 and your
// own routers and hotspot, without connecting to any of them, so it needs no passwords.
//
// On first start it lists the networks in range: tap your own (up to 4) and Start. The
// choice is kept, and the Networks button changes it. Then, for each network in turn for
// 200 ms: tune to its channel and send
// its router a small frame every few milliseconds (a probe request addressed to it). The
// router acknowledges each one at once, and each acknowledgement carries channel state
// information (CSI): how strongly each Wi-Fi sub-carrier arrived. A person moving anywhere
// near one of those paths changes it. Each path learns its own still level, and the screen
// says "I see you!" when any path is well above it.
//
// Recalibrate: keep still for 3 s while it learns the quiet level. Serial: "log" turns on
// a line every 100 ms; "shot" saves the screen; "tap X Y" touches the screen there;
// "test" runs a cued still/walk test.
#include <M5Unified.h>
#include <WiFi.h>
#include <Preferences.h>
#include "esp_wifi.h"

enum { SUB = 64, MAXP = 4, HIST = 120 };
static const uint32_t DWELL_MS = 200, SETTLE_MS = 15, POKE_MS = 15, WINDOW_MS = 2000;   // 15 ms: ~20 readings a second a path, light on shared Wi-Fi

struct Path {
  char name[33];
  uint8_t bssid[6];
  int channel;
  float amp[HIST][SUB];                     // recent CSI amplitudes, newest at head
  uint32_t at[HIST];
  int head, filled;
  uint32_t count;
  int8_t rssi;
  float baseline, calibSum, last;
  uint32_t lastOver;
};
static Path path[MAXP];
static int nPaths;
static volatile int current = -1;           // the path being poked now
static volatile uint32_t hopAt;
static TaskHandle_t hopHandle;
static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;

static void onCsi(void *, wifi_csi_info_t *d) {
  int p = current;
  if (p < 0 || d->len < 2 * SUB || millis() - hopAt < SETTLE_MS) return;
  static const uint8_t zero[6] = {0};
  // Acknowledgements carry no sender address; anything else must come from the router.
  if (memcmp(d->mac, zero, 6) && memcmp(d->mac, path[p].bssid, 6)) return;
  if (d->rx_ctrl.rssi < -80) return;        // garbled frames
  float amp[SUB], sum = 0;
  for (int k = 0; k < SUB; k++) {
    float im = d->buf[2 * k], re = d->buf[2 * k + 1];
    amp[k] = sqrtf(im * im + re * re);
    sum += amp[k];
  }
  if (sum < 1) return;
  for (int k = 0; k < SUB; k++) amp[k] *= SUB / sum;
  portENTER_CRITICAL_ISR(&lock);
  Path &x = path[p];
  memcpy(x.amp[x.head], amp, sizeof amp);
  x.at[x.head] = millis();
  x.head = (x.head + 1) % HIST;
  if (x.filled < HIST) x.filled++;
  x.count++;
  x.rssi = d->rx_ctrl.rssi;
  portEXIT_CRITICAL_ISR(&lock);
}

// Hop between the paths, poking each router while on its channel.
static void hopTask(void *) {
  uint8_t me[6];
  esp_wifi_get_mac(WIFI_IF_STA, me);
  uint8_t f[40];
  for (int i = 0;; i = (i + 1) % nPaths) {
    current = -1;
    esp_wifi_set_channel(path[i].channel, WIFI_SECOND_CHAN_NONE);
    hopAt = millis();
    current = i;
    // A probe request addressed to the router, offering only OFDM rates, so its replies
    // use the modulation that carries CSI.
    memset(f, 0, sizeof f);
    f[0] = 0x40;
    memcpy(f + 4, path[i].bssid, 6);
    memcpy(f + 10, me, 6);
    memcpy(f + 16, path[i].bssid, 6);
    const uint8_t body[] = {0, 0, 1, 8, 0x8c, 0x12, 0x98, 0x24, 0xb0, 0x48, 0x60, 0x6c};
    memcpy(f + 24, body, sizeof body);
    while (millis() - hopAt < DWELL_MS) {
      esp_wifi_80211_tx(WIFI_IF_STA, f, 24 + sizeof body, true);
      vTaskDelay(pdMS_TO_TICKS(POKE_MS));
    }
  }
}

// How much one path is changing: per sub-carrier standard deviation over the last 2 s,
// relative to its level, averaged (percent). -1 if too few readings.
static float movement(int p, int *n) {
  static float r[HIST][SUB];
  static uint32_t at[HIST];
  int filled;
  portENTER_CRITICAL(&lock);
  filled = path[p].filled;
  memcpy(r, path[p].amp, sizeof r);
  memcpy(at, path[p].at, sizeof at);
  portEXIT_CRITICAL(&lock);
  uint32_t now = millis();
  static int idx[HIST];
  int m = 0;
  for (int i = 0; i < filled; i++) if (now - at[i] < WINDOW_MS) idx[m++] = i;
  *n = m;
  if (m < 10) return -1;
  float tot = 0;
  int used = 0;
  for (int k = 0; k < SUB; k++) {
    float mean = 0, v = 0;
    for (int j = 0; j < m; j++) mean += r[idx[j]][k];
    mean /= m;
    if (mean < 0.2f) continue;
    for (int j = 0; j < m; j++) v += (r[idx[j]][k] - mean) * (r[idx[j]][k] - mean);
    tot += sqrtf(v / m) / mean;
    used++;
  }
  return used ? 100 * tot / used : -1;
}

static float threshold(const Path &p) { return p.baseline + fmaxf(1.5f, 0.5f * p.baseline); }

// ---- screen ------------------------------------------------------------------------------
static int W, H;
static const int TOP_H = 44, STATE_Y = 50, STATE_H = 62, ROWS_Y = 124, ROW_H = 34;

static void drawTop(const char *l1, const char *l2, uint16_t bg) {
  M5.Display.fillRect(0, 0, W, TOP_H, bg);
  M5.Display.setTextColor(TFT_WHITE, bg);
  M5.Display.setTextDatum(top_left);
  M5.Display.setFont(&fonts::FreeSansBold9pt7b);
  M5.Display.drawString(l1, 8, 4);
  M5.Display.setFont(&fonts::Font2);
  M5.Display.drawString(l2, 8, 25);
}

static void drawState(const char *text, uint16_t bg) {
  static const char *last;
  static uint16_t lastBg;
  if (text == last && bg == lastBg) return;
  last = text;
  lastBg = bg;
  M5.Display.fillRoundRect(6, STATE_Y, W - 12, STATE_H, 10, bg);
  M5.Display.setTextColor(TFT_WHITE, bg);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setFont(&fonts::FreeSansBold18pt7b);
  M5.Display.drawString(text, W / 2, STATE_Y + STATE_H / 2);
}

// One row per path: its name, and a bar of its movement against its own threshold (the
// white mark), red when over.
static void drawPath(int i, float m, bool calibrating) {
  // Drawn in place (the label once, then the bar's two parts), so nothing flickers.
  static bool labelled[MAXP];
  int y = ROWS_Y + i * ROW_H;
  if (!labelled[i]) {
    labelled[i] = true;
    M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    M5.Display.setTextDatum(top_left);
    M5.Display.setFont(&fonts::Font2);
    char s[48];
    snprintf(s, sizeof s, "%s (ch %d)", path[i].name, path[i].channel);
    M5.Display.drawString(s, 8, y);
  }
  int bx = 8, bw = W - 16, by = y + 17, bh = 12;
  M5.Display.drawRect(bx, by, bw, bh, TFT_DARKGREY);
  float thr = threshold(path[i]), full = calibrating ? 10 : 2 * thr;
  int w = m < 0 ? 0 : (int)(fminf(m / full, 1) * (bw - 2));
  M5.Display.fillRect(bx + 1, by + 1, w, bh - 2, calibrating ? TFT_DARKGREY : m > thr ? TFT_RED : TFT_GREEN);
  M5.Display.fillRect(bx + 1 + w, by + 1, bw - 2 - w, bh - 2, TFT_BLACK);
  if (!calibrating) M5.Display.drawFastVLine(bx + bw / 2, by + 1, bh - 2, TFT_WHITE);
}

// Two buttons along the bottom of the radar screen.
static const int BTN_Y = 272, BTN_H = 42;
static void drawButton(int x, int w, const char *label, uint16_t bg) {
  M5.Display.fillRoundRect(x, BTN_Y, w, BTN_H, 8, bg);
  M5.Display.setTextColor(TFT_WHITE, bg);
  M5.Display.setTextDatum(middle_center);
  M5.Display.setFont(&fonts::FreeSansBold9pt7b);
  M5.Display.drawString(label, x + w / 2, BTN_Y + BTN_H / 2);
}

static void screenshot() {
  static uint16_t row[320];
  Serial.printf("SHOT %d %d\n", W, H);
  for (int y = 0; y < H; y++) {
    M5.Display.readRect(0, y, W, 1, row);
    Serial.write((const uint8_t *)row, W * 2);
  }
  Serial.flush();
}

// ---- the cued test (serial "test") -----------------------------------------------------
static const char *STEP[] = {"KEEP STILL", "WALK AROUND", "KEEP STILL", "WALK AROUND", "KEEP STILL"};
static uint32_t testStart;
static const char *testStep() {
  if (!testStart) return NULL;
  uint32_t t = millis() - testStart;
  if (t < 3000) return "GET READY";
  int i = (t - 3000) / 10000;
  if (i >= 5) { testStart = 0; Serial.println("test done"); return NULL; }
  return STEP[i];
}

// ---- main ----------------------------------------------------------------------------------
static int calibN;                          // > 0 while learning the still level
static const int CALIB_SAMPLES = 30;

static void startCalibration() {
  calibN = 1;
  for (int i = 0; i < nPaths; i++) path[i].calibSum = 0;
}

// ---- input: touch, or serial commands for testing ----------------------------------------
static int fakeX = -1, fakeY = -1;          // "tap X Y" over serial: a touch there
static bool logging;                        // "log": a line every 100 ms, off by default

// Serial commands, then the touch screen: returns true with the point if it was clicked.
static bool clicked(int &x, int &y) {
  static char line[24];
  static int len;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line[len] = 0;
      if (!strcmp(line, "shot")) screenshot();
      if (!strcmp(line, "test")) testStart = millis();
      if (!strcmp(line, "log")) logging = !logging;
      if (!strncmp(line, "tap ", 4)) sscanf(line + 4, "%d %d", &fakeX, &fakeY);
      len = 0;
    } else if (len < 23) line[len++] = c;
  }
  M5.update();
  if (fakeX >= 0) { x = fakeX; y = fakeY; fakeX = -1; return true; }
  auto t = M5.Touch.getDetail();
  if (!t.wasClicked()) return false;
  x = t.x;
  y = t.y;
  return true;
}

// ---- choosing the networks: on the screen, kept in flash ----------------------------------
static Preferences prefs;
static char saved[MAXP][33];
static int nSaved;

static void loadSaved() {
  prefs.begin("radar", true);
  nSaved = min((int)prefs.getUChar("n", 0), (int)MAXP);
  for (int i = 0; i < nSaved; i++) prefs.getString(("s" + String(i)).c_str(), saved[i], sizeof saved[i]);
  prefs.end();
}

static void save() {
  prefs.begin("radar", false);
  prefs.putUChar("n", nSaved);
  for (int i = 0; i < nSaved; i++) prefs.putString(("s" + String(i)).c_str(), saved[i]);
  prefs.end();
}

// The networks in range: 2.4 GHz, named, one entry per name (the strongest), strongest first.
struct Seen { char name[33]; uint8_t bssid[6]; int channel, rssi; };
enum { MAXSEEN = 7 };
static Seen seen[MAXSEEN];
static int nSeen;

static void scan() {
  nSeen = 0;
  int n = WiFi.scanNetworks(false, true);
  for (int i = 0; i < n && nSeen < MAXSEEN; i++) {          // results come strongest first
    String name = WiFi.SSID(i);
    if (!name.length() || WiFi.channel(i) > 14) continue;
    bool dup = false;
    for (int j = 0; j < nSeen; j++) dup |= name == seen[j].name;
    if (dup) continue;
    Seen &x = seen[nSeen++];
    strlcpy(x.name, name.c_str(), sizeof x.name);
    memcpy(x.bssid, WiFi.BSSID(i), 6);
    x.channel = WiFi.channel(i);
    x.rssi = WiFi.RSSI(i);
  }
  WiFi.scanDelete();
}

static bool isSaved(const char *name) {
  for (int i = 0; i < nSaved; i++) if (!strcmp(saved[i], name)) return true;
  return false;
}

// Tap your own networks, then Start: the choice is saved and the CoreS3 restarts into the
// radar. Never returns.
static void pickNetworks() {
  const int ROW_Y = 48, ROW = 31;
  for (;;) {
    M5.Display.fillScreen(TFT_BLACK);
    drawTop("Pick your networks", "Only ones you own. Up to 4.", TFT_NAVY);
    M5.Display.setTextDatum(middle_center);
    M5.Display.setFont(&fonts::Font2);
    M5.Display.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    M5.Display.drawString("Scanning...", W / 2, 150);
    scan();
    bool on[MAXSEEN];
    for (int i = 0; i < nSeen; i++) on[i] = isSaved(seen[i].name);
    bool redraw = true, rescan = false;
    while (!rescan) {
      int count = 0;
      for (int i = 0; i < nSeen; i++) count += on[i];
      if (redraw) {
        redraw = false;
        M5.Display.fillRect(0, ROW_Y, W, BTN_Y - ROW_Y, TFT_BLACK);
        if (!nSeen) {
          M5.Display.setTextDatum(middle_center);
          M5.Display.drawString("No 2.4 GHz networks found", W / 2, 150);
        }
        for (int i = 0; i < nSeen; i++) {
          int y = ROW_Y + i * ROW;
          M5.Display.fillRoundRect(6, y, W - 12, ROW - 4, 6, on[i] ? TFT_DARKGREEN : 0x2104);
          M5.Display.setTextColor(TFT_WHITE, on[i] ? TFT_DARKGREEN : 0x2104);
          M5.Display.setTextDatum(middle_left);
          M5.Display.setFont(&fonts::Font2);
          String name = seen[i].name;                 // trimmed to leave room for the numbers
          while (name.length() > 1 && M5.Display.textWidth(name) > W - 120) name.remove(name.length() - 1);
          M5.Display.drawString(name, 14, y + (ROW - 4) / 2);
          char s[24];
          snprintf(s, sizeof s, "ch %d  %d dBm", seen[i].channel, seen[i].rssi);
          M5.Display.setTextDatum(middle_right);
          M5.Display.drawString(s, W - 14, y + (ROW - 4) / 2);
        }
        char s[16];
        snprintf(s, sizeof s, "Start (%d)", count);
        drawButton(6, W / 2 - 9, "Rescan", TFT_DARKGREY);
        drawButton(W / 2 + 3, W / 2 - 9, s, count ? TFT_DARKCYAN : TFT_DARKGREY);
      }
      int tx, ty;
      if (!clicked(tx, ty)) { delay(10); continue; }
      if (ty >= BTN_Y) {
        if (tx < W / 2) rescan = true;
        else if (count) {
          nSaved = 0;
          for (int i = 0; i < nSeen; i++) if (on[i]) strlcpy(saved[nSaved++], seen[i].name, 33);
          save();
          ESP.restart();
        }
      } else {
        int i = (ty - ROW_Y) / ROW;
        if (ty >= ROW_Y && i < nSeen && (on[i] || count < MAXP)) { on[i] = !on[i]; redraw = true; }
      }
    }
  }
}

// The saved networks that are in range now. All missing: none.
static void findPaths() {
  for (int attempt = 0; attempt < 3 && nPaths < nSaved; attempt++) {
    drawTop("Wi-Fi radar", "Looking for your networks...", TFT_NAVY);
    scan();
    nPaths = 0;
    for (int w = 0; w < nSaved; w++)
      for (int i = 0; i < nSeen; i++)
        if (!strcmp(seen[i].name, saved[w])) {
          Path &p = path[nPaths++];
          strlcpy(p.name, saved[w], sizeof p.name);
          memcpy(p.bssid, seen[i].bssid, 6);
          p.channel = seen[i].channel;
          Serial.printf("path %s: channel %d, %d dBm\n", p.name, p.channel, seen[i].rssi);
          break;
        }
  }
}

void setup() {
  M5.begin();
  Serial.begin(115200);
  M5.Display.setRotation(1);                // portrait on the CoreS3, as the other demos
  W = M5.Display.width();
  H = M5.Display.height();
  M5.Display.fillScreen(TFT_BLACK);
  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  esp_wifi_stop();                          // the raw frame rate is set while stopped
  esp_wifi_config_80211_tx_rate(WIFI_IF_STA, WIFI_PHY_RATE_6M);
  esp_wifi_start();
  delay(500);
  loadSaved();
  if (nSaved) findPaths();
  if (!nPaths) pickNetworks();                // first start, or none of them in range
  wifi_csi_config_t c = {};
  c.lltf_en = true;
  c.channel_filter_en = false;
  c.dump_ack_en = true;                     // acknowledgements carry CSI too
  esp_wifi_set_csi_config(&c);
  esp_wifi_set_csi_rx_cb(onCsi, NULL);
  esp_wifi_set_csi(true);
  wifi_promiscuous_filter_t f = {.filter_mask = WIFI_PROMIS_FILTER_MASK_ALL};
  esp_wifi_set_promiscuous_filter(&f);
  esp_wifi_set_promiscuous(true);
  xTaskCreatePinnedToCore(hopTask, "hop", 4096, NULL, 5, &hopHandle, 0);
  char s[48];
  snprintf(s, sizeof s, "%d Wi-Fi paths. No camera, no mic.", nPaths);
  drawTop("Wi-Fi radar", s, TFT_NAVY);
  drawButton(6, W / 2 - 9, "Recalibrate", TFT_DARKGREY);
  drawButton(W / 2 + 3, W / 2 - 9, "Networks", TFT_DARKCYAN);
  startCalibration();
}

void loop() {
  int tx, ty;
  if (clicked(tx, ty) && ty >= BTN_Y) {
    if (tx < W / 2) startCalibration();
    else {                                    // stop hopping and poking, then choose again
      esp_wifi_set_promiscuous(false);
      esp_wifi_set_csi(false);
      vTaskDelete(hopHandle);
      pickNetworks();
    }
  }

  static uint32_t last;
  if (millis() - last < 100) { delay(5); return; }
  last = millis();

  bool seen = false;
  char out[200];
  int o = snprintf(out, sizeof out, "paths");
  for (int i = 0; i < nPaths; i++) {
    int n;
    float m = movement(i, &n);
    Path &p = path[i];
    p.last = m;
    if (m >= 0) {
      if (calibN) { if (calibN > 5) p.calibSum += m; }
      else if (m > threshold(p)) p.lastOver = millis();
      else p.baseline += 0.005f * (m - p.baseline);
    }
    if (!calibN && p.lastOver && millis() - p.lastOver < 1500) seen = true;
    drawPath(i, m, calibN);
    o += snprintf(out + o, sizeof out - o, "  %d:%.1f/%.1f(%d)", i, m, calibN ? 0 : threshold(p), n);
  }
  if (calibN && ++calibN > CALIB_SAMPLES) {
    for (int i = 0; i < nPaths; i++) path[i].baseline = path[i].calibSum / (CALIB_SAMPLES - 5);
    calibN = 0;
  }
  const char *state = calibN ? "Keep still..." : seen ? "I see you!" : "All quiet";
  uint16_t bg = calibN ? TFT_DARKGREY : seen ? TFT_RED : TFT_DARKGREEN;
  const char *step = testStep();
  if (step) { state = step; bg = strstr(step, "WALK") ? TFT_ORANGE : TFT_BLUE; }
  drawState(state, bg);
  if (logging || testStart) Serial.printf("%s  state %s  step %s\n", out, calibN ? "calibrating" : seen ? "seen" : "quiet",
                step ? step : "-");
}
