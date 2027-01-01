/*
  lora-pocsag firmware: POCSAG pager transmitter/receiver on 70 cm with LoRa boards.

  One sketch for all boards; the profile follows the board chosen in the Arduino IDE (board.h):
    LilyGO T3 V1.6.1      (ESP32    + SX1278)  Arduino board: "ESP32 PICO-D4", Partition: Minimal SPIFFS
    Heltec WiFi LoRa 32 V3 (ESP32-S3 + SX1262) Arduino board: "Heltec WiFi LoRa 32(V3)"
    ESP32 DevKit + Ebyte E22-400M30S (SX1268)  Arduino board: "ESP32 Dev Module", Partition: Minimal SPIFFS

  Libraries (Library Manager): RadioLib, U8g2, NimBLE-Arduino (2.x)

  Control: USB serial 115200 (line ending "Newline") or Bluetooth LE (Nordic UART),
  or the web console (webui/pocsag_console.html). Type /help for commands.
  Lines starting with '@' are JSON events for the web console:
    @CFG config   @RX received page   @TX transmit result   @CW carrier on/off
    @RSSI live signal level   @LOGEND end of /log replay   @CAL board-to-board tuning   @OK / @ERR
    @DAP DAPNET link status   @NET WiFi / access point / web console status

  DAPNET: with WiFi networks known (/wifi add) and a registered transmitter (/dapnet name, /dapnet key), /dapnet 1
  logs the board into the DAPNET core; pages routed to it go out in its assigned time slots.

  Web console: /web pass <password> and /web 1 serve the console from the board itself
  (http://<board address>/, login /web user + password); with no known WiFi in range the board
  opens its own network (name = Bluetooth name, password = web password) at 192.168.4.1.
*/

#include <Wire.h>
#include <U8g2lib.h>
#include <stdarg.h>
#include <Preferences.h>
#include <Ticker.h>
#include "board.h"
#include "radio.h"
#include "msg_log.h"
#include "ble_link.h"
#include "wifi_link.h"
#include "dapnet.h"
#include "web_console.h"

// ---------------- defaults (used until changed at runtime and stored with /save) ----------------
static const float    FREQ_MHZ        = 439.9875;   // DAPNET channel
static const int32_t  DEFAULT_CORR_HZ = 0;
static const uint32_t DEFAULT_RIC     = 123456;     // placeholder; set yours with /ric. Never a leading 0 (octal!)
static const bool     DEFAULT_MON     = false;      // true = show pages for every RIC
static const int8_t   DEFAULT_PWR     = 10;         // dBm
static const bool     DEFAULT_LED     = true;
static const bool     DEFAULT_BLE     = true;
static const bool     DEFAULT_WEB     = true;       // web console on; password per board, on the display
static const char*    DEFAULT_CALL    = "XX9YYY";   // placeholder until set with /call
static const uint8_t  DEFAULT_TXMAX   = 10;         // s, transmit time limit
static const uint32_t DEFAULT_DEST    = 123456;     // destination RIC offered in the web console
static const uint8_t  TXMAX_MIN = 2, TXMAX_MAX = 60;

// ---------------- runtime settings ----------------
static int32_t  corrHz     = DEFAULT_CORR_HZ;
static uint32_t myRic      = DEFAULT_RIC;
static bool     monAll     = DEFAULT_MON;
static int8_t   txPwr      = DEFAULT_PWR;
static bool     ledEnabled = DEFAULT_LED;
static bool     bleEnabled = DEFAULT_BLE;
static uint32_t blePin     = 0;                     // default derived from MAC
static char     callsign[12] = "XX9YYY";
static bool     autoId     = true;
static float    rxBw       = BW_DEFAULT;
static uint8_t  txMax      = DEFAULT_TXMAX;
static uint32_t lastDest   = DEFAULT_DEST;          // last RIC a page was sent to, kept by /save
static bool     dapOn      = false;                 // DAPNET transmitter link
static bool     webOn      = DEFAULT_WEB;           // web console served by the board
static bool     webAp      = true;                  // own access point when no known WiFi

static Preferences prefs;
static PocsagRadio radio;
static MsgLog      msgLog;
BleLink ble;
DualOut out(ble);                                   // USB serial + paired BLE phone
static WifiLink   wifi;
static Dapnet     dap(wifi);
static WebConsole web;
static bool webLoginPending = false;                // default web login still to show on the OLED
static volatile bool dapChanged = false;            // DAPNET / WiFi / web status changed
static uint16_t dapRev = 0;                        // bumped on every DAPNET/WiFi setting change

// per-board web password (8 digits, from the chip ID; differs from the Bluetooth PIN), until changed
static String defaultWebPass() {
  uint64_t mac = ESP.getEfuseMac();
  uint32_t h = (uint32_t)(mac ^ (mac >> 29)) * 2654435761UL;
  char b[12]; snprintf(b, sizeof b, "%08lu", (unsigned long)(10000000UL + h % 90000000UL));
  return String(b);
}

static inline float curFreq() { return FREQ_MHZ + corrHz / 1e6f; }
// Group RICs: extra addresses treated like our own (alert, unread). Stored at once, without /save.
static const uint8_t GROUP_MAX = 8;
static uint32_t groupRic[GROUP_MAX];
static uint8_t  groupN = 0;
static int8_t groupFind(uint32_t ric) {
  for (uint8_t i = 0; i < groupN; i++) if (groupRic[i] == ric) return i;
  return -1;
}
static bool isMine(uint32_t ric) { return ric == myRic || groupFind(ric) >= 0; }
// the decoder passes every page: onPage() counts them all and drops the ones not wanted
static inline uint32_t rxMask() { return 0; }

// ---------------- status LED ----------------
// Driven from an esp_timer (Ticker), so it keeps blinking while loop() is blocked in a transmission.
//   TX / carrier: 5 Hz blink   RX own RIC: 3 blinks   RX other RIC: 1 blink   idle: flash every 5 s
static Ticker ledTicker;
static volatile int  ledToggles = 0;     // remaining edges, -1 = until ledIdle()
static volatile bool ledState   = false;
static void ledWrite(bool on) { ledState = on; digitalWrite(PIN_LED, on ? HIGH : LOW); }
static void ledTick() {
  if (ledToggles == 0) { if (ledState) ledWrite(false); return; }
  ledWrite(!ledState);
  if (ledToggles > 0) ledToggles--;
}
static void ledStart(int toggles, uint32_t halfPeriodMs) {
  ledTicker.detach();
  ledWrite(false);
  if (!ledEnabled) return;
  ledToggles = toggles;
  ledTick();
  ledTicker.attach_ms(halfPeriodMs, ledTick);
}
static void ledBlink(int count, uint32_t periodMs) { ledStart(count * 2, periodMs / 2); }
static void ledBusy() { ledStart(-1, 100); }
static void ledIdle() { ledTicker.detach(); ledToggles = 0; ledWrite(false); }
static bool ledQuiet() { return ledToggles == 0; }

// ---------------- OLED + logging ----------------
// U8g2 with a full frame buffer (1 KB RAM) so the log can use any font. Three sizes,
// switched with /font; medium is the classic 8x8 look.
U8G2_SSD1306_128X64_NONAME_F_HW_I2C oled(U8G2_R0, PIN_OLED_RST, PIN_SCL, PIN_SDA);
struct OledFont { const uint8_t* font; uint8_t cols, rows; int8_t lineOff; const char* name; };
static const OledFont OLED_FONTS[] = {
  { u8g2_font_5x7_tr,              25, 9, 0, "small" },     // 5x7:  9 lines x 25 characters
  { u8g2_font_chroma48medium8_8r,  16, 8, 1, "medium" },    // 8x8:  8 lines x 16 characters
  { u8g2_font_7x13_tr,             18, 5, 1, "large" },     // 7x13: 5 lines x 18 characters
};
static const uint8_t OLED_FONT_N = sizeof(OLED_FONTS) / sizeof(OLED_FONTS[0]);
static const uint8_t DEFAULT_FONT = 1;
static uint8_t oledBuf[25 * 9];                // big enough for every font
U8G2LOG oledLog;
static bool oledOk = false;
static uint8_t oledFont = DEFAULT_FONT;
static bool bootLog  = true;                   // start-up lines on the OLED; afterwards the pager screen
static bool scrDirty = true;                   // pager screen must be redrawn

static void logf(const char* fmt, ...) {
  char buf[256];
  va_list ap; va_start(ap, fmt); vsnprintf(buf, sizeof(buf), fmt, ap); va_end(ap);
  out.print(buf);
  if (oledOk && bootLog) oledLog.print(buf);
}

static void oledSetFont(uint8_t i) {           // clears the log
  if (i >= OLED_FONT_N) i = DEFAULT_FONT;
  oledFont = i;
  if (!oledOk) return;
  const OledFont& f = OLED_FONTS[i];
  oled.setFont(f.font);
  oled.setFontRefHeightText();
  oledLog.begin(oled, f.cols, f.rows, oledBuf);
  oledLog.setLineHeightOffset(f.lineOff);
  oledLog.setRedrawMode(0);            // redraw on newline
  oled.clearDisplay();
  scrDirty = true;
}

static void oledInit() {
  if (PIN_VEXT >= 0) { pinMode(PIN_VEXT, OUTPUT); digitalWrite(PIN_VEXT, LOW); }   // Heltec: power the OLED
  Wire.begin(PIN_SDA, PIN_SCL);
  delay(100);                          // OLED reset / supply settle
  oled.setBusClock(400000);            // U8g2 sets the Wire clock itself on every transfer
  oled.begin();
  Preferences p;                       // the font is needed before the rest of the settings load
  p.begin("pocsag", true);
  uint8_t f = p.getUChar("font", DEFAULT_FONT);
  p.end();
  oledOk = true;
  oledSetFont(f);
}

// Flash the whole display negative and back (SSD1306 "inverse display" command), e.g. as a
// pager-style alert. Run from loop(), never from a timer: it talks I2C.
static uint8_t  flashLeft = 0;
static uint32_t flashAt = 0;
static void oledInvert(bool on) {
  if (!oledOk) return;
  u8x8_t* u = oled.getU8x8();
  u8x8_cad_StartTransfer(u);
  u8x8_cad_SendCmd(u, on ? 0xA7 : 0xA6);     // 0xA7 inverse, 0xA6 normal
  u8x8_cad_EndTransfer(u);
}
static void oledFlash(uint8_t times) { flashLeft = times * 2; flashAt = millis() - 1000; }
static void serviceFlash() {
  if (!flashLeft || millis() - flashAt < 250) return;
  flashAt = millis();
  flashLeft--;
  oledInvert(flashLeft & 1);                  // odd = negative; ends on normal
}

// ---------------- JSON helpers ----------------
static void jsonStr(String& o, const char* s) {
  o += '"';
  for (; *s; s++) {
    char c = *s;
    if (c == '"' || c == '\\') { o += '\\'; o += c; }
    else if ((uint8_t)c < 0x20) { char b[8]; snprintf(b, sizeof b, "\\u%04x", (uint8_t)c); o += b; }
    else o += c;
  }
  o += '"';
}
static void emitEvt(const char* type, const String& json) {
  out.print('@'); out.print(type); out.print(' '); out.println(json);
}
static void emitMsg(const char* type, const char* msg) {
  String j = "{\"msg\":"; jsonStr(j, msg); j += "}"; emitEvt(type, j);
}

static void check(int16_t st, const char* what) {
  if (st != RADIOLIB_ERR_NONE) {
    logf("ERR %s: %d\n", what, st);
    while (true) { delay(1000); }
  }
}
static void warnIf(int16_t st, const char* what) {
  if (st != RADIOLIB_ERR_NONE) {
    char m[64]; snprintf(m, sizeof m, "%s failed, code %d", what, st);
    logf("ERR %s %d\n", what, st);
    emitMsg("ERR", m);
  }
}

// Fingerprint of everything /save stores: lets every connected console (USB, Bluetooth, WiFi)
// show the same "unsaved changes" state, whoever made the change.
static uint32_t savedKey = 0;
static uint32_t settingsKey() {
  String k = String(corrHz) + '|' + myRic + '|' + monAll + '|' + txPwr + '|' + ledEnabled + '|' + oledFont + '|' + bleEnabled + '|' +
             blePin + '|' + callsign + '|' + autoId + '|' + String(rxBw, 1) + '|' + txMax + '|' + lastDest + '|' +
             dapOn + '|' + dap.host + '|' + dap.port + '|' + dap.name + '|' + dap.key + '|' +
             webOn + '|' + webAp + '|' + web.user + '|' + web.pass;
  for (uint8_t i = 0; i < wifi.netCount; i++) k += '|' + wifi.nets[i].ssid + '\x01' + wifi.nets[i].pass;
  uint32_t h = 2166136261UL;                               // FNV-1a
  for (size_t i = 0; i < k.length(); i++) { h ^= (uint8_t)k[i]; h *= 16777619UL; }
  return h;
}

static void emitCfg() {
  String bws = "[";
  for (size_t i = 0; i < BW_COUNT; i++) { if (i) bws += ','; bws += String(BW_LIST[i], 1); }
  bws += "]";
  char b[720];
  snprintf(b, sizeof b,
    "{\"board\":\"%s\",\"freq\":%.4f,\"corr\":%ld,\"eff\":%.5f,\"baud\":%u,\"inv\":%s,"
    "\"ric\":%lu,\"mon\":%s,\"pwr\":%d,\"pmin\":%d,\"pmax\":%d,\"step\":%d,\"led\":%s,"
    "\"ble\":%s,\"blename\":\"%s\",\"call\":\"%s\",\"autoid\":%s,\"pnote\":\"%s\","
    "\"bw\":%.1f,\"bwss\":%s,\"txmax\":%u,\"txmin\":%u,\"txmaxmax\":%u,\"logn\":%u,\"dest\":%lu,\"bws\":",
    BOARD_NAME, FREQ_MHZ, (long)corrHz, curFreq(), POCSAG_BAUD, POCSAG_INVERT ? "true" : "false",
    (unsigned long)myRic, monAll ? "true" : "false", txPwr, PWR_MIN, PWR_MAX, FREQ_STEP_HZ,
    ledEnabled ? "true" : "false", bleEnabled ? "true" : "false", ble.name().c_str(),
    callsign, autoId ? "true" : "false", PWR_NOTE,
    rxBw, BW_SINGLE_SIDED ? "true" : "false", txMax, TXMAX_MIN, TXMAX_MAX, MsgLog::LOG_N,
    (unsigned long)lastDest);
  String d = ",\"font\":" + String(oledFont) + ",\"dap\":" + String(dapOn ? "true" : "false") + ",\"wnets\":[";
  for (uint8_t i = 0; i < wifi.netCount; i++) {          // passwords never leave the board
    if (i) d += ',';
    d += "{\"ssid\":"; jsonStr(d, wifi.nets[i].ssid.c_str());
    d += ",\"pass\":" + String(wifi.nets[i].pass.length() ? "true" : "false") + "}";
  }
  d += "],\"wmax\":" + String(WifiLink::MAX_NETS);
  d += ",\"web\":" + String(webOn ? "true" : "false") + ",\"webuser\":";
  jsonStr(d, web.user.c_str());
  d += ",\"webpass\":" + String(web.ready() ? "true" : "false") + ",\"webap\":" + String(webAp ? "true" : "false");
  d += ",\"webdef\":" + String(web.pass == defaultWebPass() ? "true" : "false");
  d += ",\"unsaved\":" + String(settingsKey() != savedKey ? "true" : "false") + ",\"up\":" + String(millis() / 1000);
  d += ",\"gmax\":" + String(GROUP_MAX) + ",\"groups\":[";
  for (uint8_t i = 0; i < groupN; i++) { if (i) d += ','; d += String(groupRic[i]); }
  d += "]";
  d += ",\"apname\":"; jsonStr(d, BleLink::defaultName().c_str());
  d += ",\"dsrv\":";
  jsonStr(d, (dap.host + ":" + String(dap.port)).c_str());
  d += ",\"dname\":";
  jsonStr(d, dap.name.c_str());
  d += ",\"dkey\":" + String(dap.key.length() ? "true" : "false") + ",\"drev\":" + String(dapRev);
  emitEvt("CFG", String(b) + bws + d + "}");
}

// ---------------- buzzer + unread reminder (own and group RICs only) ----------------
// Buzzer (active 5 V type, through an NPN transistor) on IO13, push button to GND on IO4.
// IO26 can't be used: it is wired to the radio's DIO0 output on this board.
static const uint8_t  PIN_BUZZER    = 13;       // HIGH = sound
static const uint8_t  PIN_READ_BTN  = 4;        // LOW = pressed (internal pull-up)
static const uint32_t ALERT_MS      = 8000;     // pager rhythm: 4 short beeps every second
static const uint32_t REMIND_MS     = 300000;   // one short beep every 5 min while unread
static const uint32_t REMIND_LEN_MS = 120;
static Ticker bzTicker;
static volatile uint8_t  bzMode = 0;            // 0 silent, 1 alert, 2 reminder beep
static volatile uint32_t bzAt   = 0;
static uint16_t unreadCount = 0;                // pages for us since the button was last pressed
static uint32_t heardCount  = 0;                // pages for any RIC since the button was last pressed (or start)
static uint32_t remindAt    = 0;
// Unread pages for us, apart from the message memory that /mon 1 fills up quickly.
// Page number k (0 = first after the button) is in slot k % INBOX_N, in flash as "m<slot>".
static const uint8_t INBOX_N = 10;
static InboxMsg inbox[INBOX_N];
static uint8_t inboxCount() { return unreadCount < INBOX_N ? unreadCount : INBOX_N; }
static const InboxMsg& inboxAt(uint8_t i) { return inbox[(unreadCount - inboxCount() + i) % INBOX_N]; }   // 0 = oldest
static Preferences unreadPrefs;                 // unread count, survives a reboot
static void scrNewPage();
static void scrRead(bool any);

static void bzTick() {                          // every 10 ms from a timer, keeps running if loop() blocks
  uint32_t t = millis() - bzAt;
  bool on = false;
  if (bzMode == 1) {
    if (t >= ALERT_MS) bzMode = 0;
    else { uint32_t c = t % 1000; on = c < 680 && c % 170 < 100; }
  } else if (bzMode == 2) {
    if (t >= REMIND_LEN_MS) bzMode = 0; else on = true;
  }
  digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
}
static void bzStart(uint8_t mode) { bzMode = 0; bzAt = millis(); bzMode = mode; }

static void unreadInit() {
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_BUZZER, OUTPUT);
  pinMode(PIN_READ_BTN, INPUT_PULLUP);
  bzTicker.attach_ms(10, bzTick);
  unreadPrefs.begin("pocsagbuz", false);
  unreadCount = unreadPrefs.getUShort("unreadn", 0);
  for (uint8_t i = 0; i < inboxCount(); i++) {
    char k[6]; snprintf(k, sizeof k, "m%u", i);
    if (unreadPrefs.getBytes(k, &inbox[i], sizeof inbox[i]) != sizeof inbox[i]) { inbox[i].ric = 0; strcpy(inbox[i].text, "?"); }
    inbox[i].text[sizeof inbox[i].text - 1] = 0;
  }
  remindAt = millis();
}
static void unreadAdd(uint32_t ric, const char* text) {
  const uint8_t slot = unreadCount % INBOX_N;
  inbox[slot].ric = ric;
  strncpy(inbox[slot].text, text, sizeof inbox[slot].text - 1);
  inbox[slot].text[sizeof inbox[slot].text - 1] = 0;
  char k[6]; snprintf(k, sizeof k, "m%u", slot);
  unreadPrefs.putBytes(k, &inbox[slot], sizeof inbox[slot]);
  if (unreadCount < 65529) unreadCount++; else unreadCount -= INBOX_N - 1;      // same slot order
  unreadPrefs.putUShort("unreadn", unreadCount);
  remindAt = millis();
  bzStart(1);
  scrNewPage();
}
static void unreadClear() {
  bzMode = 0;
  const bool any = unreadCount > 0;
  if (any) unreadPrefs.putUShort("unreadn", 0);
  unreadCount = 0;
  heardCount = 0;
  scrRead(any);
  logf("alles gelezen\n");
}
static void unreadService() {                   // from loop()
  if (unreadCount && millis() - remindAt >= REMIND_MS) { remindAt = millis(); bzStart(2); }
  static bool raw = false, pressed = false;
  static uint32_t since = 0;
  bool now = digitalRead(PIN_READ_BTN) == LOW;
  if (now != raw) { raw = now; since = millis(); }
  if (raw != pressed && millis() - since >= 40) { pressed = raw; if (pressed) unreadClear(); }
}

// ---------------- pager screen ----------------
// After the start-up lines the OLED shows the number of pages received for any RIC. Unread pages
// for us come up one at a time (long ones in parts), with the counter after the last one.
static const uint32_t BOOTLOG_MS = 15000;       // keep the start-up lines this long
static const uint32_t PART_MS    = 6000;        // time per message, or per part of a long one
static uint32_t    bootLogUntil = 0;
static const char* splash = nullptr;            // short notice: new message / marked as read
static uint32_t    splashAt = 0, splashMs = 0, partAt = 0;
static uint8_t     scrMsg = 0, scrMsgs = 0, scrPart = 0, scrParts = 1;

static void scrSplash(const char* s, uint32_t ms) {
  bootLog = false; splash = s; splashAt = millis(); splashMs = ms; scrDirty = true;
}
static void scrNewPage() { scrMsg = 255; scrPart = 0; scrSplash("NIEUW BERICHT", 1500); }   // 255 = newest
static void scrRead(bool any) {
  scrMsg = scrPart = 0;
  scrSplash(any ? "Berichten gelezen" : "Teller op 0", 2000);
}

// split at spaces where possible; returns the number of lines
static const uint8_t WRAP_MAX = 16;
static uint8_t wrapText(const char* s, uint8_t cols, char lines[][26]) {
  uint8_t n = 0;
  while (*s == ' ') s++;
  while (*s && n < WRAP_MAX) {
    size_t len = strlen(s), take = len;
    if (len > cols) {
      take = cols;
      while (take > 0 && s[take] != ' ') take--;
      if (take == 0) take = cols;                // one long word: cut it
    }
    memcpy(lines[n], s, take); lines[n][take] = 0;
    for (char* c = lines[n]; *c; c++) if ((uint8_t)*c < 32 || (uint8_t)*c > 126) *c = ' ';
    n++; s += take;
    while (*s == ' ') s++;
  }
  return n;
}

static void drawCentered(const uint8_t* font, int y, const char* s) {
  oled.setFont(font);
  oled.drawStr((128 - oled.getStrWidth(s)) / 2, y, s);
}

static void drawMessage(const InboxMsg& e) {
  static const uint8_t ROWS[] = { 6, 5, 4 }, LINE_H[] = { 8, 9, 13 }, ASC[] = { 7, 8, 10 };   // per /font
  static char lines[WRAP_MAX][26];
  const uint8_t f = oledFont;
  uint8_t n = wrapText(e.text[0] ? e.text : "(toonoproep)", OLED_FONTS[f].cols, lines);
  scrParts = n ? (n + ROWS[f] - 1) / ROWS[f] : 1;
  if (scrPart >= scrParts) scrPart = 0;
  char h[32];
  oled.setFont(u8g2_font_5x7_tr);
  snprintf(h, sizeof h, "%u/%u", scrMsg + 1, scrMsgs);
  oled.drawStr(0, 7, h);
  if (e.ric && e.ric != myRic) { snprintf(h, sizeof h, "groep %lu", (unsigned long)e.ric); drawCentered(u8g2_font_5x7_tr, 7, h); }
  if (scrParts > 1) {
    snprintf(h, sizeof h, "deel %u/%u", scrPart + 1, scrParts);
    oled.drawStr(128 - oled.getStrWidth(h), 7, h);
  }
  oled.drawHLine(0, 9, 128);
  oled.setFont(OLED_FONTS[f].font);
  for (uint8_t r = 0; r < ROWS[f] && scrPart * ROWS[f] + r < n; r++)
    oled.drawStr(0, 11 + ASC[f] + r * LINE_H[f], lines[scrPart * ROWS[f] + r]);
}

static void drawCount() {
  char b[12]; snprintf(b, sizeof b, "%lu", (unsigned long)heardCount);
  drawCentered(u8g2_font_logisoso28_tn, 32, b);
  drawCentered(u8g2_font_6x12_tr, 47, heardCount == 1 ? "bericht ontvangen" : "berichten ontvangen");
  char h[28];
  if (!radio.afcOn()) strcpy(h, "bijregelen uit");
  else if (!radio.afcSeen()) strcpy(h, "afwijking -- Hz");
  else snprintf(h, sizeof h, "afwijking %+ld Hz", (long)radio.afcHz());
  drawCentered(u8g2_font_5x7_tr, 62, h);
}

static void serviceScreen() {                   // from loop(); only redraws when something changed
  if (!oledOk) return;
  if (bootLog) {
    if ((webLoginPending && !unreadCount) || (int32_t)(millis() - bootLogUntil) < 0) return;
    bootLog = false; scrDirty = true; partAt = millis();
  }
  if (splash && millis() - splashAt >= splashMs) { splash = nullptr; scrDirty = true; partAt = millis(); }
  if (!splash && scrMsgs && millis() - partAt >= PART_MS) {
    partAt = millis();
    scrDirty = true;
    if (scrMsg < scrMsgs && scrPart + 1 < scrParts) scrPart++;
    else { scrPart = 0; scrMsg = (scrMsg + 1) % (scrMsgs + 1); }      // scrMsg == scrMsgs: the counter
  }
  if (!scrDirty) return;
  scrDirty = false;
  scrMsgs = inboxCount();
  if (scrMsgs && scrMsg > scrMsgs) scrMsg = scrMsgs - 1;
  oled.clearBuffer();
  if (splash) drawCentered(u8g2_font_6x12_tr, 36, splash);
  else if (scrMsg < scrMsgs) drawMessage(inboxAt(scrMsg));
  else drawCount();
  oled.sendBuffer();
}

// frequency correction measured on a received signal: tell the consoles, refresh the counter screen
static void afcReport() {
  out.printf("@AFC {\"on\":%s,\"seen\":%s,\"hz\":%ld,\"err\":%ld}\n", radio.afcOn() ? "true" : "false",
             radio.afcSeen() ? "true" : "false", (long)radio.afcHz(), (long)radio.afcErr());
}
// The last correction is kept in flash as the starting point after days without power. Written at
// most once per 10 min and only after a real change.
static int32_t afcSaved = 0;
static void serviceAfc() {
  static uint32_t savedAt = 0;
  if (radio.afcOn() && radio.afcSeen() && labs(radio.afcHz() - afcSaved) > 200 &&
      millis() - savedAt > (savedAt ? 600000UL : 20000UL)) {
    savedAt = millis(); afcSaved = radio.afcHz(); prefs.putInt("afchz", afcSaved);
  }
  static uint16_t rev = 0;
  if (radio.afcRev() == rev) return;
  rev = radio.afcRev();
  static int32_t shown = INT32_MAX;             // redraw only for a new value: it takes ~30 ms
  if (shown != radio.afcHz() && scrMsg >= scrMsgs) scrDirty = true;
  shown = radio.afcHz();
  afcReport();
}

static void screenState() {                     // for /unread: what the OLED shows now
  if (bootLog) out.println("screen: start-up lines");
  else if (splash) out.printf("screen: %s\n", splash);
  else if (scrMsg < scrMsgs)
    out.printf("screen: message %u/%u part %u/%u: %s\n", scrMsg + 1, scrMsgs, scrPart + 1, scrParts, inboxAt(scrMsg).text);
  else out.printf("screen: count %lu\n", (unsigned long)heardCount);
}

// ---------------- received pages ----------------
static void emitRx(const LogEntry& e, long age, bool replay) {
  String j = "{\"id\":" + String(e.id) + ",\"ric\":" + String(e.ric) + ",\"func\":" +
             (e.func < 0 ? String("null") : String(e.func)) + ",\"text\":";
  jsonStr(j, e.text);
  j += ",\"numeric\":" + String(e.numeric < 0 ? "null" : (e.numeric ? "true" : "false"));
  j += ",\"fixes\":" + (e.fixes < 0 ? String("null") : String(e.fixes));
  j += ",\"bad\":" + (e.bad < 0 ? String("null") : String(e.bad));
  j += ",\"rssi\":" + (e.rssi10 == INT16_MIN ? String("null") : String(e.rssi10 / 10.0f, 1));
  j += ",\"age\":" + (age < 0 ? String("null") : String(age));
  if (replay) j += ",\"replay\":true";
  j += "}";
  emitEvt("RX", j);
}

static void onPage(const RxPage& p) {
  const bool mine = isMine(p.ric);
  heardCount++;
  scrDirty = true;
  if (mine) { ledBlink(3, 300); unreadAdd(p.ric, p.text); } else ledBlink(1, 150);
  if (!mine && !monAll) return;
  if (mine && !p.text[0]) oledFlash(5);   // tone-only page for us: flash the display
  logf("RX %lu%s\n%s\n", (unsigned long)p.ric, p.bad > 0 ? " ERR" : (p.fixes > 0 ? " fix" : ""),
       p.text[0] ? p.text : "(tone)");
  const LogEntry& e = msgLog.add(p.ric, p.func, p.text, p.numeric, p.fixes, p.bad, p.rssi, mine);
  emitRx(e, 0, false);
}

static void replayLog() {
  for (uint8_t i = 0; i < msgLog.count(); i++) {
    const LogEntry& e = msgLog.at(i);
    emitRx(e, msgLog.ageSec(e), true);
  }
  emitEvt("LOGEND", "{\"n\":" + String(msgLog.count()) + "}");
}

// /test [RIC:]text: handle a page as if it had just been received (own RIC by default), nothing is sent
static bool splitRicText(const String& s, uint32_t& ric, String& text);
static void testPage(const String& arg) {
  uint32_t ric = 0; String text;
  if (!splitRicText(arg, ric, text) || !ric) { ric = myRic; text = arg; }
  RxPage p; p.ric = ric; p.func = 3; p.text = text.c_str(); p.numeric = 0; p.fixes = 0; p.bad = 0; p.rssi = NAN;
  onPage(p);
}

// ---------------- transmit with time limit ----------------
static Ticker txWatch;
static void txWatchFire() { radio.abortTx(); }    // timer context: only sets a flag

static int16_t txPage(uint32_t ric, char kind, String& text, uint8_t func, bool dapnet);

// kind: 'a' alphanumeric, 'n' numeric, 't' tone only
static void doTx(uint32_t ric, char kind, String text) {   // by value: RadioLib wants String&
  if (ric == 0 || ric > 2097151UL) { emitMsg("ERR", "RIC out of range (1..2097151)"); return; }
  lastDest = ric;
  if (kind == 'a' && autoId && callsign[0]) {               // identify the station
    String up = text; up.toUpperCase();
    if (up.indexOf(callsign) < 0) text = String(callsign) + " " + text;
  }
  float air = pocsagAirtime(ric, kind, text.length());
  if (air > txMax) {
    char m[96]; snprintf(m, sizeof m, "page would take %.1f s on air, limit is %u s (/txmax)", air, txMax);
    emitMsg("ERR", m);
    return;
  }
  txPage(ric, kind, text, RADIOLIB_PAGER_FUNC_AUTO, false);
}

// key up, send, report; dapnet = page relayed from DAPNET (no ERR toasts for the console user)
static int16_t txPage(uint32_t ric, char kind, String& text, uint8_t func, bool dapnet) {
  ledBusy();
  txWatch.once_ms((uint32_t)(txMax * 1000UL + 500), txWatchFire);   // hard stop if anything hangs
  uint32_t t0 = millis();
  int16_t st = radio.transmit(ric, kind, text, func);
  txWatch.detach();
  ledIdle();
  float took = (millis() - t0) / 1000.0f;
  const char* pfx = dapnet ? "DTX" : "TX";
  if (st == RADIOLIB_ERR_TX_TIMEOUT) logf("%s %lu ABORTED\n", pfx, (unsigned long)ric);
  else logf("%s %lu %s\n", pfx, (unsigned long)ric, st == RADIOLIB_ERR_NONE ? "ok" : "FAIL");
  String j = "{\"ric\":" + String(ric) + ",\"kind\":\"" + String(kind) + "\",\"ok\":" +
             (st == RADIOLIB_ERR_NONE ? "true" : "false") + ",\"code\":" + String(st) +
             ",\"airtime\":" + String(took, 2);
  if (func != RADIOLIB_PAGER_FUNC_AUTO) j += ",\"func\":" + String(func);
  if (dapnet) j += ",\"src\":\"dapnet\"";
  j += ",\"text\":";
  jsonStr(j, text.c_str());
  j += "}";
  emitEvt("TX", j);
  if (st == RADIOLIB_ERR_TX_TIMEOUT && !dapnet) emitMsg("ERR", "transmission stopped by the time limit");
  return st;
}

// ---------------- live RSSI ----------------
static uint32_t rssiUntil = 0, rssiLast = 0;
static void serviceRssi() {
  if (!rssiUntil) return;
  if ((int32_t)(millis() - rssiUntil) > 0) { rssiUntil = 0; emitEvt("RSSI", "{\"on\":false}"); return; }
  if (millis() - rssiLast < 250) return;
  rssiLast = millis();
  emitEvt("RSSI", "{\"dbm\":" + String(radio.rssiNow(), 1) + "}");
}

// ---------------- board-to-board frequency alignment ----------------
// Base board: /calbeacon sends short LoRa packets on the channel.
// Board to tune: /calsync listens in LoRa mode; the chip reports each packet's frequency error,
// the correction is moved and the error measured again, learning the chip's sign and scale
// from the first step (secant method), until the boards agree within ~120 Hz.
static void emitCal(const String& json) { emitEvt("CAL", json); }

static void calBeacon(long count) {
  count = constrain(count, 5L, 60L);
  logf("CAL beacon x%ld\n", count);
  emitCal("{\"role\":\"beacon\",\"state\":\"start\",\"count\":" + String(count) + "}");
  ledBusy();
  int16_t st = radio.calEnter(curFreq());
  if (!st) st = radio.calBeacon(callsign, (uint8_t)count);
  int16_t st2 = radio.calExit(curFreq());
  ledIdle();
  warnIf(st, "calibration beacon");
  warnIf(st2, "restart receiver");
  emitCal("{\"role\":\"beacon\",\"state\":\"done\",\"ok\":" + String(st == 0 ? "true" : "false") + "}");
  logf("CAL beacon end\n");
}

static void calSync(long waitSec) {
  waitSec = constrain(waitSec, 5L, 120L);
  const int32_t startCorr = corrHz;
  logf("CAL sync, waiting\n");
  emitCal("{\"role\":\"sync\",\"state\":\"listen\",\"wait\":" + String(waitSec) + "}");
  ledBusy();
  int16_t st = radio.calEnter(curFreq());
  // Secant method: start by assuming "measured error = Hz to move", then learn the real
  // ratio (sign and scale) from how the error changed after each step. Converges in 2-5
  // rounds even if the chip reports the error with the opposite sign or a wrong scale.
  float err = 0, gain = 1.0f, prevErr = 0, prevStep = 0;
  bool havePrev = false;
  uint8_t got = 0;
  bool done = false, heard = false;
  for (uint8_t round = 0; !st && round < 6; round++) {
    st = radio.calMeasure(curFreq(), 4, round == 0 ? waitSec * 1000UL : 3000UL, 1500UL, err, got);
    if (st || !got) break;
    heard = true;
    emitCal("{\"role\":\"sync\",\"state\":\"round\",\"round\":" + String(round + 1) +
            ",\"err\":" + String(err, 0) + ",\"n\":" + String(got) + ",\"corr\":" + String(corrHz) + "}");
    if (fabsf(err) < 120.0f) { done = true; break; }        // aligned within ~2 synth steps
    if (havePrev && fabsf(prevStep) > 50.0f) {
      float g = (prevErr - err) / prevStep;                 // change of measured error per Hz moved
      if (fabsf(g) > 0.2f && fabsf(g) < 5.0f) gain = g;
    }
    float step = constrain(err / gain, -40000.0f, 40000.0f);
    int32_t before = corrHz;
    corrHz += (int32_t)lroundf(step);
    prevStep = (float)(corrHz - before);
    prevErr = err; havePrev = true;
  }
  int16_t st2 = radio.calExit(curFreq());
  ledIdle();
  warnIf(st, "calibration receive");
  warnIf(st2, "restart receiver");
  if (!heard) {
    corrHz = startCorr;
    emitCal("{\"role\":\"sync\",\"state\":\"done\",\"ok\":false,\"msg\":\"no calibration signal heard\"}");
    logf("CAL: nothing heard\n");
    return;
  }
  String j = "{\"role\":\"sync\",\"state\":\"done\",\"ok\":" + String(done ? "true" : "false") +
             ",\"corr\":" + String(corrHz) + ",\"change\":" + String(corrHz - startCorr) +
             ",\"residual\":" + String(err, 0);
  if (!done) j += ",\"msg\":\"signal lost before the error was below 120 Hz\"";
  j += "}";
  emitCal(j);
  logf("CAL %+ld Hz\nres %.0f Hz\n", (long)(corrHz - startCorr), err);
  emitCfg();
}

// ---------------- DAPNET ----------------
static void emitDap() {
  uint32_t left = 0;
  int8_t slot = dap.slotNow(&left);
  String j = "{\"on\":" + String(dapOn ? "true" : "false") + ",\"state\":\"" + dap.stateName() +
             "\",\"online\":" + String(dap.state() == Dapnet::ONLINE ? "true" : "false") +
             ",\"slots\":\"" + dap.slotText() + "\",\"slot\":" + String(slot) +
             ",\"q\":" + String(dap.queued()) + ",\"rx\":" + String(dap.rxCount) +
             ",\"tx\":" + String(dap.txCount) + ",\"drop\":" + String(dap.dropCount);
  j += "}";
  emitEvt("DAP", j);
}

// WiFi station, own access point and web console
static void emitNet() {
  String j = "{\"on\":" + String(wifi.active() ? "true" : "false");
  String ws = wifi.ssid();
  if (ws.length()) { j += ",\"ssid\":"; jsonStr(j, ws.c_str()); }
  if (wifi.searching()) j += ",\"scan\":true";
  if (wifi.up()) j += ",\"ip\":\"" + WiFi.localIP().toString() + "\",\"wrssi\":" + String(WiFi.RSSI());
  if (wifi.apOn()) j += ",\"ap\":true,\"apip\":\"" + WiFi.softAPIP().toString() + "\",\"apn\":" + String(wifi.apClients());
  if (wifi.asleep()) j += ",\"sleep\":true";
  j += ",\"web\":" + String(web.running() ? "true" : "false") + ",\"webn\":" + String(web.clients()) + "}";
  emitEvt("NET", j);
}

// WiFi and web console on/off after a settings change (DAPNET or the web console needs WiFi)
static void netApply() {
  wifi.apName = BleLink::defaultName();
  wifi.apPass = web.pass;
  wifi.apEnabled = webOn && webAp && web.ready();
  // WiFi when DAPNET needs it, or for the web console if there's a network to join or the board's
  // own network may open (WifiLink switches the radio off again when that window passes unused)
  bool forWeb = webOn && web.ready() && (wifi.netCount || wifi.apEnabled);
  if (dapOn || forWeb) wifi.start(); else wifi.stop();
  wifi.reconsider();
  if (webOn && web.ready() && wifi.active()) {
    if (!web.running()) {
      if (web.begin()) logf("web on, port 80\n");
      else logf("web start failed\n%s\n", esp_err_to_name(web.lastError()));
    }
  }
  else web.end();
  dapChanged = true;
}

static void dapApply() {                       // (re)start or stop after a settings change
  netApply();
  if (dapOn) dap.start(); else dap.stop();
  dapChanged = true;
}

// send the next DAPNET page if it fits into the current slot
static void serviceDapTx() {
  if (!dapOn) return;
  const DapPage* p = dap.peek();
  if (!p) return;
  String text = p->text;
  char kind;
  if (p->func == 0) kind = 'n';
  else if (p->func == 1 || text.length() == 0) kind = 't';
  else kind = 'a';
  float air = pocsagAirtime(p->ric, kind, text.length());
  if (air > txMax) {
    logf("DTX %lu too long\n", (unsigned long)p->ric);
    dap.pop(); dap.dropCount++;
    return;
  }
  if (!dap.slotOpen(air)) return;
  uint32_t ric = p->ric;
  uint8_t func = p->func;
  dap.pop();
  if (txPage(ric, kind, text, kind == 't' ? RADIOLIB_PAGER_FUNC_AUTO : func, true) == RADIOLIB_ERR_NONE)
    dap.txCount++;
  dapChanged = true;
}

static void dapCommand(String arg) {
  String sub = arg, val;
  int sp = arg.indexOf(' ');
  if (sp > 0) { sub = arg.substring(0, sp); val = arg.substring(sp + 1); val.trim(); }
  sub.toLowerCase();
  if (sub == "" ) { logf("DAPNET %s\n", dapOn ? dap.stateName() : "off"); emitDap(); return; }
  if (sub == "1" || sub == "on" || sub == "0" || sub == "off") {
    dapOn = (sub == "1" || sub == "on");
    if (dapOn && !dap.configured()) emitMsg("ERR", "add a network with /wifi add, set /dapnet name and /dapnet key first");
    dapApply();
  }
  else if (sub == "name") {
    if (val.length() < 3 || val.length() > 20) { emitMsg("ERR", "use /dapnet name <transmitter name>"); return; }
    val.toLowerCase(); dap.name = val; if (dapOn) dap.start();
  }
  else if (sub == "key") {
    if (val.length() < 4 || val.indexOf(' ') >= 0) { emitMsg("ERR", "use /dapnet key <auth key>"); return; }
    dap.key = val; if (dapOn) dap.start();
    emitMsg("OK", "auth key set");
  }
  else if (sub == "server") {
    int c = val.lastIndexOf(':');
    String h = c > 0 ? val.substring(0, c) : val;
    long pt = c > 0 ? val.substring(c + 1).toInt() : 43434;
    if (!h.length() || pt <= 0 || pt > 65535) { emitMsg("ERR", "use /dapnet server host[:port]"); return; }
    dap.host = h; dap.port = (uint16_t)pt; if (dapOn) dap.start();
  }
  else { emitMsg("ERR", "use /dapnet [0|1|name N|key K|server host:port]"); return; }
  dapRev++;
  emitCfg();
}

// /wifi                 list known networks
// /wifi add SSID|PASS    add one, or change its password (also: /wifi SSID|PASS, /wifi SSID PASS)
// /wifi del SSID         forget one (or its number from the list)
// /wifi clear            forget all (also: /wifi -)
static void wifiList() {
  if (!wifi.netCount) { logf("WiFi: none\n"); return; }
  for (uint8_t i = 0; i < wifi.netCount; i++)
    out.printf("  %u  %s%s\n", i + 1, wifi.nets[i].ssid.c_str(), wifi.nets[i].pass.length() ? "" : "  (open)");
}
static void saveWifi() {
  prefs.putUChar("wn", wifi.netCount);
  for (uint8_t i = 0; i < WifiLink::MAX_NETS; i++) {
    char ks[6], kp[6]; snprintf(ks, sizeof ks, "ws%u", i); snprintf(kp, sizeof kp, "wp%u", i);
    if (i < wifi.netCount) { prefs.putString(ks, wifi.nets[i].ssid); prefs.putString(kp, wifi.nets[i].pass); }
    else if (prefs.isKey(ks)) { prefs.remove(ks); prefs.remove(kp); }
  }
  if (prefs.isKey("wssid")) { prefs.remove("wssid"); prefs.remove("wpass"); }   // old single-network keys
}
static void groupCommand(String arg) {
  String sub = arg, val;
  int sp = arg.indexOf(' ');
  if (sp > 0) { sub = arg.substring(0, sp); val = arg.substring(sp + 1); val.trim(); }
  sub.toLowerCase();
  if (!arg.length()) {
    out.printf("Group RICs (%u of %u):\n", groupN, GROUP_MAX);
    for (uint8_t i = 0; i < groupN; i++) out.printf("  %lu\n", (unsigned long)groupRic[i]);
    return;
  }
  long v = val.toInt();
  if (sub == "clear") groupN = 0;
  else if (sub == "add") {
    if (v <= 0 || v > 2097151L) { emitMsg("ERR", "RIC must be 1..2097151"); return; }
    if (isMine((uint32_t)v)) { emitMsg("ERR", "this RIC is already in use"); return; }
    if (groupN >= GROUP_MAX) { emitMsg("ERR", "group list full (8), remove one first"); return; }
    groupRic[groupN++] = (uint32_t)v;
  } else if (sub == "del") {
    int8_t i = groupFind((uint32_t)v);
    if (i < 0) { emitMsg("ERR", "no such group RIC (see /group)"); return; }
    for (uint8_t k = i; k + 1 < groupN; k++) groupRic[k] = groupRic[k + 1];
    groupN--;
  } else { emitMsg("ERR", "use /group [add N | del N | clear]"); return; }
  scrDirty = true;
  prefs.putUChar("grpn", groupN);
  prefs.putBytes("grp", groupRic, sizeof groupRic);
  warnIf(radio.setFilter(myRic, rxMask()), "set filter");
  emitMsg("OK", "group RICs updated");
  emitCfg();
}
static void wifiCommand(String arg) {
  const bool clean = settingsKey() == savedKey;    // nothing else waiting for /save
  String sub = arg, val;
  int sp = arg.indexOf(' ');
  if (sp > 0) { sub = arg.substring(0, sp); val = arg.substring(sp + 1); val.trim(); }
  String lsub = sub; lsub.toLowerCase();
  if (!arg.length()) { wifiList(); emitCfg(); return; }
  if (arg == "-" || lsub == "clear") {
    wifi.clearNets();
    emitMsg("OK", "all WiFi networks forgotten");
  } else if (lsub == "del" || lsub == "rm") {
    int8_t i = wifi.findNet(val);
    if (i < 0 && val.length() && val.length() <= 2 && isdigit((unsigned char)val[0])) i = (int8_t)(val.toInt() - 1);
    if (i < 0 || !wifi.removeNet((uint8_t)i)) { emitMsg("ERR", "no such WiFi network (see /wifi)"); return; }
    emitMsg("OK", "WiFi network forgotten");
  } else {
    String e = (lsub == "add") ? val : arg;          // "/wifi SSID|PASS" still works
    // "SSID|PASSWORD" (SSID may contain spaces), or "SSID PASSWORD" split at the last space
    int k = e.indexOf('|');
    if (k < 0) k = e.lastIndexOf(' ');
    String ss = k > 0 ? e.substring(0, k) : e, pw = k > 0 ? e.substring(k + 1) : String();
    if (!ss.length() || ss.length() > 32 || pw.length() > 63) { emitMsg("ERR", "use /wifi add SSID|PASSWORD"); return; }
    bool known = wifi.findNet(ss) >= 0;
    if (!wifi.addNet(ss, pw)) {
      char m[64]; snprintf(m, sizeof m, "WiFi list full (%u networks), remove one first", WifiLink::MAX_NETS);
      emitMsg("ERR", m); return;
    }
    emitMsg("OK", known ? "WiFi password changed" : "WiFi network added");
  }
  saveWifi();                                  // kept at once, no /save needed
  if (clean) savedKey = settingsKey();
  netApply();
  if (dapOn) dap.start();                      // configured() depends on the network list
  dapRev++;
  emitCfg();
}

// /web               status and address
// /web 0|1           web console on/off
// /web user NAME     login name (default admin)
// /web pass PASS     login password, 8..63 characters; also the board's own WiFi password
// /web ap 0|1        open the board's own WiFi when no known network is in range
static void webStatus() {
  if (!webOn) { logf("web off (/web 1)\n"); return; }
  if (!web.ready()) { logf("web: no password\n(/web pass ...)\n"); return; }
  if (!web.running()) { logf("web NOT running\n%s\n", esp_err_to_name(web.lastError())); return; }
  if (wifi.up()) logf("web http://%s/\n", WiFi.localIP().toString().c_str());
  if (wifi.apOn()) logf("AP %s\nweb http://%s/\n", BleLink::defaultName().c_str(), WiFi.softAPIP().toString().c_str());
  if (wifi.asleep()) logf("WiFi off: no network\nto join, own WiFi\nunused (/web ap 1)\n");
  else if (!wifi.up() && !wifi.apOn()) logf("web: no WiFi yet\n");
  if (web.pass == defaultWebPass()) logf("login %s\npw %s\n", web.user.c_str(), web.pass.c_str());
}
static void webCommand(String arg) {
  String sub = arg, val;
  int sp = arg.indexOf(' ');
  if (sp > 0) { sub = arg.substring(0, sp); val = arg.substring(sp + 1); val.trim(); }
  sub.toLowerCase();
  if (sub == "") { webStatus(); emitNet(); return; }
  if (sub == "1" || sub == "on" || sub == "0" || sub == "off") {
    webOn = (sub == "1" || sub == "on");
    if (webOn && !web.ready()) emitMsg("ERR", "set a password first: /web pass <8 to 63 characters>");
  }
  else if (sub == "user") {
    bool ok = val.length() >= 1 && val.length() <= 32 && val.indexOf(':') < 0 && val.indexOf(' ') < 0;
    if (!ok) { emitMsg("ERR", "use /web user <name> (no spaces or colons)"); return; }
    web.end(); web.user = val;
    emitMsg("OK", "web login name changed");
  }
  else if (sub == "pass") {
    if (val == "-") val = defaultWebPass();         // back to the board's own password (on the display)
    if (val.length() < 8 || val.length() > 63) { emitMsg("ERR", "the password needs 8 to 63 characters"); return; }
    web.end(); web.pass = val;
    emitMsg("OK", val == defaultWebPass() ? "web password back to the board's default" : "web password set");
  }
  else if (sub == "ap") { webAp = (val.toInt() != 0); }      // also reopens a timed-out access point
  else { emitMsg("ERR", "use /web [0|1|user NAME|pass PASSWORD|ap 0|1]"); return; }
  netApply();
  dapRev++;
  emitCfg();
  webStatus();
}

// ---------------- commands ----------------
static bool splitRicText(const String& s, uint32_t& ric, String& text) {
  int sep = s.indexOf(':');
  if (sep <= 0) return false;
  ric = (uint32_t)s.substring(0, sep).toInt();
  text = s.substring(sep + 1);
  return true;
}

static void help() {
  out.println(F(
    "Commands:\n"
    "  RIC:text        transmit alphanumeric page\n"
    "  /n RIC:digits   transmit numeric page (0-9 * U space - ( ) )\n"
    "  /tone RIC       transmit tone-only page\n"
    "  /txmax s        transmit time limit, 2..60 s (pages that would take longer are refused)\n"
    "  /f              show frequency and correction\n"
    "  /u [Hz] /d [Hz] tune up / down (default 100 Hz)\n"
    "  /c Hz           set absolute correction, e.g. /c -1250\n"
    "  /afc 0|1        follow the frequency of received signals (saved at once); no argument = status\n"
    "  /cw [s]         unmodulated carrier for measuring (default 5 s, capped by /txmax)\n"
    "  /bw kHz         receive filter bandwidth (chip units, see /cfg bws)\n"
    "  /calbeacon [n]  send n calibration packets (base board, default 40, ~6 s)\n"
    "  /calsync [s]    tune to a base board's /calbeacon, wait up to s seconds (default 30)\n"
    "  /rssi 0|1       stream live signal level for 2 minutes\n"
    "  /ric N          own RIC (receive filter)\n"
    "  /mon 0|1        1 = show pages for every RIC\n"
    "  /group          list group RICs (max 8)   /group add N   /group del N   /group clear\n"
    "  /pwr dBm        TX power (see /cfg pmin..pmax)\n"
    "  /call CALL      station callsign (/call - to clear)\n"
    "  /autoid 0|1     put the callsign in front of text pages\n"
    "  /log            replay stored received pages   /logclear  forget them\n"
    "  /read           mark own pages as read   /unread  show state   /beep [1|2]  test buzzer\n"
    "  /test [RIC:]text  handle a page as if it was received (transmits nothing)\n"
    "  /led 0|1        status LED patterns\n"
    "  /font small|medium|large   OLED text size (or 0|1|2)\n"
    "  /ble 0|1        Bluetooth LE console   /blepin NNNNNN   /bleforget\n"
    "  /wifi           list WiFi networks for DAPNET (up to 8, tried wherever you are)\n"
    "  /wifi add SSID|PASS   add one or change its password   /wifi del SSID   /wifi clear\n"
    "  /dapnet [0|1]   DAPNET transmitter link on/off; no argument = status\n"
    "  /dapnet name N  transmitter name as registered   /dapnet key K  its auth key\n"
    "  /dapnet server host[:port]  (default dapnet.afu.rwth-aachen.de:43434)\n"
    "  /web [0|1]      web console served by the board; no argument = address\n"
    "  /web user N  /web pass P   its login (password 8..63, also the board's own WiFi password;\n"
    "                  /web pass - = the board's default, shown on the display at start)\n"
    "  /web ap 0|1     open the board's own WiFi when no known network is in range\n"
    "  /save           store all settings in flash\n"
    "  /cfg            print configuration (@CFG line)\n"
    "  /cls            clear the OLED\n"
    "  /help"));
}

static void bleStart() {
  if (ble.begin(ble.name().length() ? ble.name() : BleLink::defaultName(), blePin))
    logf("BLE %s\nPIN %06lu\n", ble.name().c_str(), (unsigned long)blePin);
  else
    logf("BLE start failed\n");
}

static void handleCommand(String cmd);
static void processLine(String line) {
  line.trim();
  if (line.length() == 0) return;
  if (line.startsWith("/")) { handleCommand(line); return; }
  uint32_t ric; String text;
  if (splitRicText(line, ric, text)) doTx(ric, 'a', text);
  else { out.println("Format: RIC:message"); emitMsg("ERR", "format is RIC:message"); }
}

static void handleCommand(String cmd) {
  cmd.trim();
  String arg;
  int sp = cmd.indexOf(' ');
  if (sp > 0) { arg = cmd.substring(sp + 1); arg.trim(); cmd = cmd.substring(0, sp); }
  cmd.toLowerCase();
  long n = arg.length() ? arg.toInt() : 0;

  if (cmd == "/u" || cmd == "/d" || cmd == "/c") {
    if (cmd == "/u") corrHz += arg.length() ? labs(n) : 100;
    else if (cmd == "/d") corrHz -= arg.length() ? labs(n) : 100;
    else corrHz = n;
    warnIf(radio.setFreq(curFreq()), "set frequency");
    logf("F %.5f\ncorr %+ld Hz\n", curFreq(), (long)corrHz);
    emitCfg();
  }
  else if (cmd == "/f") { logf("F %.5f\ncorr %+ld Hz\n", curFreq(), (long)corrHz); emitCfg(); }
  else if (cmd == "/afc") {
    if (arg.length()) { radio.setAfc(n != 0); prefs.putBool("afc", n != 0); scrDirty = true; }
    afcReport();
  }
  else if (cmd == "/cfg") { emitCfg(); emitDap(); emitNet(); }
  else if (cmd == "/ric" || cmd == "/mon") {
    if (cmd == "/ric") {
      if (n <= 0 || n > 2097151L) { emitMsg("ERR", "RIC must be 1..2097151"); return; }
      myRic = (uint32_t)n;
    } else monAll = (n != 0);
    warnIf(radio.setFilter(myRic, rxMask()), "set filter");
    scrDirty = true;
    logf("RIC %lu%s\n", (unsigned long)myRic, monAll ? " +mon" : "");
    emitCfg();
  }
  else if (cmd == "/pwr") {
    txPwr = (int8_t)constrain(n, (long)PWR_MIN, (long)PWR_MAX);
    if (txPwr != n) {
      char m[64]; snprintf(m, sizeof m, "power limited to %d dBm (board range %d..%d)", txPwr, PWR_MIN, PWR_MAX);
      emitMsg("ERR", m);
    }
    warnIf(radio.setPower(txPwr), "set power");
    logf("PWR %d dBm\n", txPwr);
    emitCfg();
  }
  else if (cmd == "/bw") {
    float want = arg.toFloat();
    if (want <= 0) { emitMsg("ERR", "use /bw kHz, allowed values in /cfg bws"); return; }
    rxBw = bwNearest(want);
    warnIf(radio.setRxBw(rxBw), "set bandwidth");
    logf("BW %.1f kHz\n", rxBw);
    emitCfg();
  }
  else if (cmd == "/txmax") {
    if (n < TXMAX_MIN || n > TXMAX_MAX) { emitMsg("ERR", "time limit must be 2..60 s"); return; }
    txMax = (uint8_t)n;
    emitCfg();
  }
  else if (cmd == "/rssi") {
    if (n) { rssiUntil = millis() + 120000UL; if (!rssiUntil) rssiUntil = 1; }
    else if (rssiUntil) { rssiUntil = 0; emitEvt("RSSI", "{\"on\":false}"); }
  }
  else if (cmd == "/log") { replayLog(); }
  else if (cmd == "/read") { unreadClear(); }
  else if (cmd == "/beep") { bzStart(n == 2 ? 2 : 1); }
  else if (cmd == "/test") { testPage(arg); }
  else if (cmd == "/unread") { logf("unread %u, received %lu, buzzer %u, button %s\n", unreadCount, (unsigned long)heardCount, bzMode, digitalRead(PIN_READ_BTN) == LOW ? "pressed" : "open"); screenState(); }
  else if (cmd == "/logclear") { msgLog.clear(); scrDirty = true; emitMsg("OK", "stored pages cleared"); }
  else if (cmd == "/save") {
    prefs.putInt("corrHz", corrHz);
    prefs.putUInt("ric", myRic);
    prefs.putBool("mon", monAll);
    prefs.putChar("pwr", txPwr);
    prefs.putBool("led", ledEnabled);
    prefs.putUChar("font", oledFont);
    prefs.putBool("ble", bleEnabled);
    prefs.putUInt("blepin", blePin);
    prefs.putString("call", callsign);
    prefs.putBool("autoid", autoId);
    prefs.putFloat("bw", rxBw);
    prefs.putUChar("txmax", txMax);
    prefs.putUInt("dest", lastDest);
    prefs.putBool("dapon", dapOn);
    prefs.putBool("webon", webOn);
    prefs.putBool("webap", webAp);
    prefs.putString("webuser", web.user);
    prefs.putString("webpass", web.pass);
    saveWifi();
    prefs.putString("daphost", dap.host);
    prefs.putUShort("dapport", dap.port);
    prefs.putString("dapname", dap.name);
    prefs.putString("dapkey", dap.key);
    savedKey = settingsKey();
    logf("saved\n");
    emitMsg("OK", "settings saved");
    emitCfg();                             // every console: "unsaved" is now false
  }
  else if (cmd == "/n" || cmd == "/tone") {
    uint32_t ric; String text;
    if (cmd == "/tone") { ric = (uint32_t)n; text = ""; }
    else if (!splitRicText(arg, ric, text)) { emitMsg("ERR", "use /n RIC:digits"); return; }
    doTx(ric, cmd == "/tone" ? 't' : 'n', text);
  }
  else if (cmd == "/cw") {
    long secs = constrain(arg.length() ? n : 5, 1L, (long)txMax);
    logf("CW %.5f %lds\n", curFreq(), secs);
    emitEvt("CW", "{\"on\":true,\"secs\":" + String(secs) + "}");
    int16_t st = radio.carrierOn();
    if (st == RADIOLIB_ERR_NONE) { ledBusy(); delay(secs * 1000); ledIdle(); }
    warnIf(st, "carrier");
    warnIf(radio.carrierOff(), "restart receiver");
    logf("CW end\n");
    emitEvt("CW", "{\"on\":false}");
  }
  else if (cmd == "/calbeacon") { calBeacon(arg.length() ? n : 40); }
  else if (cmd == "/calsync")   { calSync(arg.length() ? n : 30); }
  else if (cmd == "/led") {
    ledEnabled = (n != 0);
    if (ledEnabled) ledBlink(2, 200); else ledIdle();
    emitCfg();
  }
  else if (cmd == "/font") {
    String a = arg; a.trim(); a.toLowerCase();
    int8_t f = -1;
    for (uint8_t i = 0; i < OLED_FONT_N; i++)
      if (a == OLED_FONTS[i].name || a == String(i)) f = i;
    if (f < 0) { emitMsg("ERR", "font: small, medium or large"); return; }
    oledSetFont(f);
    logf("font %s\n", OLED_FONTS[f].name);
    emitCfg();
  }
  else if (cmd == "/ble") {
    bleEnabled = (n != 0);
    if (bleEnabled) bleStart(); else { ble.end(); logf("BLE off\n"); }
    emitCfg();
  }
  else if (cmd == "/blepin") {
    if (n < 100000 || n > 999999) { emitMsg("ERR", "PIN must have 6 digits"); return; }
    blePin = (uint32_t)n;
    ble.setPin(blePin);
    logf("BLE PIN %06lu\n", (unsigned long)blePin);
    emitMsg("OK", "PIN changed; /save to keep it, /bleforget to make paired phones pair again");
  }
  else if (cmd == "/bleforget") { ble.forgetBonds(); emitMsg("OK", "paired phones forgotten"); }
  else if (cmd == "/call") {
    String c = arg; c.trim(); c.toUpperCase();
    if (c == "-") c = "";
    bool ok = c.length() <= 10;
    for (size_t i = 0; ok && i < c.length(); i++) ok = isalnum((unsigned char)c[i]) || c[i] == '/';
    if (!ok) { emitMsg("ERR", "callsign: up to 10 letters, digits or /"); return; }
    strncpy(callsign, c.c_str(), sizeof(callsign) - 1); callsign[sizeof(callsign) - 1] = 0;
    logf("CALL %s\n", callsign[0] ? callsign : "(none)");
    emitCfg();
  }
  else if (cmd == "/autoid") { autoId = (n != 0); emitCfg(); }
  else if (cmd == "/wifi")   { wifiCommand(arg); }
  else if (cmd == "/group")  { groupCommand(arg); }
  else if (cmd == "/dapnet") { dapCommand(arg); }
  else if (cmd == "/web")    { webCommand(arg); }
  else if (cmd == "/cls") {
    if (oledOk && bootLog) { oledLog.print('\f'); oled.clearDisplay(); }
    out.println("OLED cleared");
    emitMsg("OK", "display cleared");
  }
  else { help(); emitMsg("ERR", "unknown command"); }
}

// ---------------- setup / loop ----------------
void setup() {
  Serial.begin(115200);
  delay(200);
  pinMode(PIN_LED, OUTPUT);
  digitalWrite(PIN_LED, LOW);
  unreadInit();
  oledInit();
  logf("%s\n", BOARD_NAME);                 // shows which board profile was compiled in

  prefs.begin("pocsag", false);
  corrHz     = prefs.getInt("corrHz", DEFAULT_CORR_HZ);
  myRic      = prefs.getUInt("ric", DEFAULT_RIC);
  monAll     = prefs.getBool("mon", DEFAULT_MON);
  if (prefs.getBytes("grp", groupRic, sizeof groupRic) == sizeof groupRic) {
    groupN = prefs.getUChar("grpn", 0);
    if (groupN > GROUP_MAX) groupN = 0;
  }
  txPwr      = (int8_t)constrain((int)prefs.getChar("pwr", DEFAULT_PWR), PWR_MIN, PWR_MAX);
  ledEnabled = prefs.getBool("led", DEFAULT_LED);
  bleEnabled = prefs.getBool("ble", DEFAULT_BLE);
  blePin     = prefs.getUInt("blepin", BleLink::defaultPin());
  prefs.getString("call", callsign, sizeof(callsign));
  autoId     = prefs.getBool("autoid", true);
  rxBw       = bwNearest(prefs.getFloat("bw", BW_DEFAULT));
  lastDest   = prefs.getUInt("dest", DEFAULT_DEST);
  dapOn      = prefs.getBool("dapon", false);
  webOn      = prefs.getBool("webon", DEFAULT_WEB);
  webAp      = prefs.getBool("webap", true);
  web.user   = prefs.getString("webuser", "admin");
  web.pass   = prefs.getString("webpass", defaultWebPass());
  if (web.pass.length() < 8) web.pass = defaultWebPass();
  {
    uint8_t wn = prefs.getUChar("wn", 0);
    for (uint8_t i = 0; i < wn && i < WifiLink::MAX_NETS; i++) {
      char ks[6], kp[6]; snprintf(ks, sizeof ks, "ws%u", i); snprintf(kp, sizeof kp, "wp%u", i);
      wifi.addNet(prefs.getString(ks, ""), prefs.getString(kp, ""));
    }
    String old = prefs.getString("wssid", "");      // settings saved by the single-network version
    if (old.length()) wifi.addNet(old, prefs.getString("wpass", ""));
  }
  dap.host   = prefs.getString("daphost", dap.host);
  dap.port   = prefs.getUShort("dapport", dap.port);
  dap.name   = prefs.getString("dapname", "");
  dap.key    = prefs.getString("dapkey", "");
  txMax      = (uint8_t)constrain((int)prefs.getUChar("txmax", DEFAULT_TXMAX), TXMAX_MIN, TXMAX_MAX);

  savedKey = settingsKey();               // what's in flash now (defaults count as saved)
  msgLog.begin();
  int16_t rs = radio.begin(curFreq(), txPwr, rxBw, myRic, rxMask(), onPage);
#if defined(RADIO_SX126X)
  if (rs == RADIOLIB_ERR_CHIP_NOT_FOUND) {       // show what is on the SPI bus before halting
    char l1[20], l2[20], l3[20];
    sx126xProbe(l1, l2, l3, sizeof l1);
    logf("chip not found\n%s\n%s\n%s\n", l1, l2, l3);
  }
#endif
  check(rs, "radio init");
  afcSaved = prefs.getInt("afchz", 0);
  if (!prefs.getBool("afc", true)) radio.setAfc(false); else radio.afcStart(afcSaved);

  logf("%.4f MHz\ncorr %+ld Hz\nBW %.1f kHz\nRIC %lu%s\n", curFreq(), (long)corrHz, rxBw,
       (unsigned long)myRic, monAll ? " +mon" : "");
  if (bleEnabled) bleStart();
  dap.onLog = [](const char* l) { logf("%s\n", l); };
  dap.onChange = []() { dapChanged = true; };
  wifi.onLog = [](const char* l) {
    logf("%s\n", l);
    if (!strncmp(l, "IP ", 3) && web.running()) logf("web http://%s/\n", l + 3);
  };
  wifi.onChange = []() { dapChanged = true; };
  out.lineSink = [](const char* s, size_t n) { web.sendText(s, n); };
  dapApply();
  webLoginPending = webOn && web.pass == defaultWebPass();   // shown once the start-up messages are done
  if (!strcmp(callsign, DEFAULT_CALL)) logf("%s\nset /call!\n", callsign);
  else logf("%s\n", callsign[0] ? callsign : "no callsign");
  out.println("Send 'RIC:message' to transmit, /help for commands.");
  emitCfg();
  ledBlink(2, 200);
  bootLogUntil = millis() + BOOTLOG_MS;
}

void loop() {
  static uint32_t lastBeat = 0;
  if (millis() - lastBeat > 5000) {
    lastBeat = millis();
    if (ledQuiet()) ledBlink(1, 40);
  }

  radio.poll();
  serviceAfc();
  wifi.service();
  dap.service();
  serviceDapTx();
  static uint32_t dapEmitted = 0;
  if (dapChanged && millis() - dapEmitted > 300) { dapChanged = false; dapEmitted = millis(); emitDap(); emitNet(); }
  serviceRssi();
  serviceFlash();
  unreadService();
  // Default web login on the OLED, after the start-up network lines (WiFi, IP, DAPNET slots) so
  // they don't scroll it away; at the latest 90 s after start.
  if (webLoginPending) {
    bool settled = dapOn ? dap.haveSlots() : (wifi.up() || wifi.apOn() || wifi.asleep() || !wifi.active());
    if (settled || millis() > 90000UL) {
      webLoginPending = false;
      if (wifi.up()) logf("web %s\n", WiFi.localIP().toString().c_str());
      else if (wifi.apOn()) logf("web %s\n", WiFi.softAPIP().toString().c_str());
      logf("login %s\npw %s\n", web.user.c_str(), web.pass.c_str());
      if (!unreadCount) bootLogUntil = millis() + BOOTLOG_MS;      // time to read it
    }
  }
  serviceScreen();
  msgLog.service();

  if (Serial.available()) processLine(Serial.readStringUntil('\n'));

  String bl;
  if (ble.readLine(bl)) processLine(bl);
  if (web.readLine(bl)) processLine(bl);
  static uint8_t webClients = 0;                // browser joined: send it the configuration
  if (web.clients() != webClients) {
    bool more = web.clients() > webClients;
    webClients = web.clients();
    dapChanged = true;
    if (more) { emitCfg(); emitDap(); emitNet(); }
  }
  static bool bleWasConnected = false;
  if (ble.connected() != bleWasConnected) {
    bleWasConnected = ble.connected();
    logf(bleWasConnected ? "BLE connected\n" : "BLE disconnected\n");
    if (bleWasConnected) { emitCfg(); emitDap(); emitNet(); }
    else rssiUntil = 0;                         // stop streaming when the phone leaves
  }
}
