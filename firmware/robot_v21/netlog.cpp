// Step 07b's logging, WiFi log server, OTA and flash files, moved into their own file. Behaviour unchanged, except:
//   - bytes typed over WiFi go to the comm task (comm.cpp) instead of loop()
//   - protocol replies for USB or WiFi arrive through consoleSend() and are written between log chunks
#include "netlog.h"
#include "config.h"
#include "comm.h"
#include "motors.h"
#include <WiFi.h>
#include <ArduinoOTA.h>
#include <LittleFS.h>
#include <time.h>
#include "secrets.h"         // WIFI_SSID, WIFI_PASS, OTA_PASSWORD. Gitignored: copy secrets.h.example to secrets.h
#ifndef OTA_PASSWORD
#error "OTA_PASSWORD is not defined: add  #define OTA_PASSWORD \"your own password\"  to secrets.h (copy secrets.h.example). There is no default."
#endif

// ---------------- Log ring ----------------
static portMUX_TYPE logMux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t  logRing[LOG_RING_BYTES];
static volatile uint32_t logHead = 0, logTail = 0;     // ever-increasing; position in the ring = value % size
static volatile uint32_t logDropped = 0;

size_t LogOut::write(const uint8_t *b, size_t n) {
  portENTER_CRITICAL(&logMux);
  if (LOG_RING_BYTES - (logHead - logTail) >= n) {
    for (size_t i = 0; i < n; i++) logRing[(logHead + i) % LOG_RING_BYTES] = b[i];
    logHead += n;
  } else {
    logDropped += n;
  }
  portEXIT_CRITICAL(&logMux);
  return n;
}
LogOut Out;

static size_t logRead(uint8_t *dst, size_t maxN) {
  portENTER_CRITICAL(&logMux);
  size_t avail = logHead - logTail;
  size_t n = avail < maxN ? avail : maxN;
  for (size_t i = 0; i < n; i++) dst[i] = logRing[(logTail + i) % LOG_RING_BYTES];
  logTail += n;
  portEXIT_CRITICAL(&logMux);
  return n;
}

// ---------------- Protocol replies for USB and WiFi ----------------
struct ConsoleMsg { uint8_t port; char text[LINE_MAX_CHARS + 8]; };
static QueueHandle_t conQ = NULL;
static volatile uint32_t conDropped = 0;

bool consoleSend(uint8_t port, const char *line) {
  if (!conQ) return false;
  ConsoleMsg m;
  m.port = port;
  strncpy(m.text, line, sizeof(m.text) - 1); m.text[sizeof(m.text) - 1] = '\0';
  if (xQueueSend(conQ, &m, 0) != pdTRUE) { conDropped = conDropped + 1; return false; }
  return true;
}

// ---------------- WiFi, OTA, flash files ----------------
static WiFiServer logServer(NET_LOG_PORT);
static WiFiClient logClient;
volatile bool otaBusy = false;
volatile bool dumpReq = false, listReq = false, clearReq = false;
bool wifiReady = false;
static uint8_t netIn[NET_IN_BYTES]; static volatile uint16_t netInHead = 0, netInTail = 0;   // bytes typed over WiFi -> comm task
static bool netStarted = false, timeSynced = false, forceRotate = false;

bool netInAvail() { return netInHead != netInTail; }
uint8_t netInRead() { uint8_t c = netIn[netInTail]; netInTail = (netInTail + 1) % NET_IN_BYTES; return c; }

struct LogFileInfo { char name[40]; uint32_t seq; uint32_t epoch; uint32_t size; };
static LogFileInfo logFiles[24]; static uint8_t logFileN = 0;        // sorted oldest first
static bool     flashOk = false;
static char     curName[40] = ""; static uint32_t curSeq = 0, curSize = 0;
static uint8_t  stage[LOG_STAGE_BYTES]; static size_t stageLen = 0;
static uint32_t lastFlushMs = 0, lastExpireMs = 0;

static void scanLogs() {
  logFileN = 0;
  File root = LittleFS.open("/");
  if (!root) return;
  File f = root.openNextFile();
  while (f && logFileN < 24) {
    const char *nm = f.name(); const char *base = strrchr(nm, '/'); base = base ? base + 1 : nm;
    unsigned long sq = 0, ep = 0;
    if (!f.isDirectory() && sscanf(base, "L%lu_%lu.txt", &sq, &ep) == 2) {
      LogFileInfo &i = logFiles[logFileN++];
      snprintf(i.name, sizeof(i.name), "/%s", base);
      i.seq = sq; i.epoch = ep; i.size = f.size();
    }
    f = root.openNextFile();
  }
  for (uint8_t a = 1; a < logFileN; a++)               // insertion sort by sequence number
    for (uint8_t b = a; b > 0 && logFiles[b].seq < logFiles[b - 1].seq; b--) { LogFileInfo t = logFiles[b]; logFiles[b] = logFiles[b - 1]; logFiles[b - 1] = t; }
}

static void removeLogAt(uint8_t idx, const char *why) {
  Out.printf("LOGS: deleting %s (%s)\n", logFiles[idx].name, why);
  LittleFS.remove(logFiles[idx].name);
  for (uint8_t i = idx; i + 1 < logFileN; i++) logFiles[i] = logFiles[i + 1];
  logFileN--;
}

// Delete files older than LOG_KEEP_HOURS. Needs the clock; files created before the clock was set have no age.
static void expireOldLogs() {
  if (!flashOk || !timeSynced) return;
  scanLogs();
  time_t now = time(nullptr);
  for (int i = (int)logFileN - 1; i >= 0; i--)
    if (logFiles[i].epoch > 0 && strcmp(logFiles[i].name, curName) != 0 && (now - (time_t)logFiles[i].epoch) > (time_t)LOG_KEEP_HOURS * 3600)
      removeLogAt(i, "older than LOG_KEEP_HOURS");
}

// Make room for one more file: age limit, file-count limit, flash-share limit. Oldest goes first.
static void makeRoomForNewFile() {
  expireOldLogs();
  scanLogs();
  while (logFileN > 0 && (logFileN >= LOG_FILES ||
         (float)LittleFS.usedBytes() + LOG_FILE_BYTES > LOG_MAX_FLASH_FRACTION * (float)LittleFS.totalBytes()))
    removeLogAt(0, logFileN >= LOG_FILES ? "file count limit" : "flash space limit");
}

static void openNewLogFile() {
  makeRoomForNewFile();
  uint32_t maxSeq = curSeq;
  for (uint8_t i = 0; i < logFileN; i++) if (logFiles[i].seq > maxSeq) maxSeq = logFiles[i].seq;
  curSeq = maxSeq + 1;
  uint32_t ep = timeSynced ? (uint32_t)time(nullptr) : 0;
  snprintf(curName, sizeof(curName), "/L%06lu_%010lu.txt", (unsigned long)curSeq, (unsigned long)ep);
  curSize = 0;
}

static void flushStage() {
  if (stageLen == 0) return;
  if (!flashOk) { stageLen = 0; return; }
  if (curName[0] == '\0' || forceRotate || curSize + stageLen > LOG_FILE_BYTES) { openNewLogFile(); forceRotate = false; }
  File f = LittleFS.open(curName, FILE_APPEND);
  if (f) {
    size_t w = f.write(stage, stageLen);
    f.close();
    curSize += w;
    if (w < stageLen) { scanLogs(); if (logFileN > 1) removeLogAt(0, "flash full"); }   // out of space: drop the oldest
  }
  stageLen = 0; lastFlushMs = millis();
}

static void stageAdd(const uint8_t *b, size_t n) {
  if (!flashOk) return;
  if (stageLen + n > LOG_STAGE_BYTES) flushStage();   // forced flush, may briefly stall the CPU
  memcpy(stage + stageLen, b, n); stageLen += n;
}

// Flash writes can stall the CPU for tens of ms, so they wait for the car to be stopped when they can.
static void flashService(uint32_t now) {
  if (stageLen == 0) return;
  bool stopped = (cmdL == 0 && cmdR == 0);
  bool idleDue = stopped && (now - lastFlushMs > LOG_FLUSH_IDLE_MS);
  bool nearlyFull = stageLen > (LOG_STAGE_BYTES * 3) / 4;
  bool oldData = (now - lastFlushMs) > LOG_FLUSH_MAX_MS;
  if (idleDue || nearlyFull || oldData) flushStage();
}

static void emitDirect(const uint8_t *b, size_t n) {   // straight to USB and WiFi, bypassing ring and flash
  Serial.write(b, n);
  if (logClient && logClient.connected()) logClient.write(b, n);
}

static void doList() {
  scanLogs();
  Out.printf("LOGS: %u files | flash %lu of %lu bytes used | limits: %d files, %d h, %.0f%% of flash | clock %s | live text dropped so far: %lu\n",
             logFileN, (unsigned long)LittleFS.usedBytes(), (unsigned long)LittleFS.totalBytes(), LOG_FILES, LOG_KEEP_HOURS,
             LOG_MAX_FLASH_FRACTION * 100.0f, timeSynced ? "set" : "NOT set (age limit inactive)", (unsigned long)logDropped);
  for (uint8_t i = 0; i < logFileN; i++)
    Out.printf("  %s  %lu bytes  created %s\n", logFiles[i].name, (unsigned long)logFiles[i].size,
               logFiles[i].epoch ? "(epoch in name)" : "(clock was not set)");
}

static void doDump() {
  flushStage();
  scanLogs();
  char hdr[80];
  uint8_t buf[256];
  for (uint8_t i = 0; i < logFileN; i++) {
    int hn = snprintf(hdr, sizeof(hdr), "\n---- %s (%lu bytes) ----\n", logFiles[i].name, (unsigned long)logFiles[i].size);
    emitDirect((const uint8_t *)hdr, hn);
    File f = LittleFS.open(logFiles[i].name, FILE_READ);
    if (!f) continue;
    size_t n;
    while ((n = f.read(buf, sizeof(buf))) > 0) { emitDirect(buf, n); vTaskDelay(1); }
    f.close();
  }
  const char *end = "\n---- end of stored logs ----\n";
  emitDirect((const uint8_t *)end, strlen(end));
}

static void doClear() {
  scanLogs();
  while (logFileN > 0) removeLogAt(0, "erase command");
  curName[0] = '\0'; stageLen = 0;
  Out.println("LOGS: all stored logs erased");
}

static void netService() {
  bool up = (WiFi.status() == WL_CONNECTED);
  wifiReady = up;
  if (!up) return;
  if (!netStarted) {
    logServer.begin();
    logServer.setNoDelay(true);
    ArduinoOTA.setHostname(NET_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.onStart([]() { otaBusy = true; Out.println("OTA upload starting, motors held"); });
    ArduinoOTA.onEnd([]() { Out.println("OTA upload done, rebooting"); });
    ArduinoOTA.onError([](ota_error_t e) { otaBusy = false; Out.printf("OTA error %d\n", (int)e); });
    ArduinoOTA.begin();
    configTime(0, 0, "pool.ntp.org", "time.google.com");
    netStarted = true;
    Out.printf("NET: log server %s port %d | OTA host %s.local | commands work over this connection\n",
               WiFi.localIP().toString().c_str(), NET_LOG_PORT, NET_HOSTNAME);
  }
  ArduinoOTA.handle();

  WiFiClient nc = logServer.accept();                  // a new connection replaces the old one
  if (nc) {
    logClient.stop(); logClient = nc; logClient.setNoDelay(true);
    Out.println("NET: log client connected. Type h and Enter for the command list");
  }
  if (logClient && logClient.connected()) {
    static uint8_t skip = 0;
    while (logClient.available()) {
      int ch = logClient.read();
      if (ch < 0) break;
      if (skip) { skip--; continue; }
      if (ch == 0xFF) { skip = 2; continue; }          // telnet option negotiation: ignore
      uint16_t nh = (netInHead + 1) % NET_IN_BYTES;
      if (nh != netInTail) { netIn[netInHead] = (uint8_t)ch; netInHead = nh; }
    }
  }
  if (!timeSynced && time(nullptr) > 1700000000) {
    timeSynced = true; forceRotate = true;             // next flash write starts a file whose name carries the real time
    Out.printf("TIME: clock set (epoch %lu) at uptime %lu ms\n", (unsigned long)time(nullptr), (unsigned long)millis());
  }
}

// Protocol replies for USB or WiFi go out after the log text queued so far.
static void consoleService() {
  ConsoleMsg m;
  while (conQ && xQueueReceive(conQ, &m, 0) == pdTRUE) {
    size_t n = strlen(m.text);
    if (m.port == PORT_USB) { Serial.write((const uint8_t *)m.text, n); Serial.write('\n'); }
    else if (m.port == PORT_NET && logClient && logClient.connected()) { logClient.write((const uint8_t *)m.text, n); logClient.write('\n'); }
  }
}

static void logTask(void *) {
  if (LOG_TO_FLASH) {
    flashOk = LittleFS.begin(true);                    // true = format the partition if it has never been used
    if (flashOk) {
      scanLogs();
      for (uint8_t i = 0; i < logFileN; i++) if (logFiles[i].seq > curSeq) curSeq = logFiles[i].seq;
      Out.printf("LOGS: flash ready, %u stored files, %lu of %lu bytes used\n", logFileN,
                 (unsigned long)LittleFS.usedBytes(), (unsigned long)LittleFS.totalBytes());
    } else {
      Out.println("LOGS: flash filesystem failed to start, no flash logging this run");
    }
  }
  uint8_t chunk[256];
  for (;;) {
    uint32_t now = millis();
    netService();
    if (dumpReq)  { dumpReq = false;  doDump(); }
    if (listReq)  { listReq = false;  doList(); }
    if (clearReq) { clearReq = false; doClear(); }
    if (logDropped) { uint32_t d = logDropped; logDropped = 0; Out.printf("[log: %lu bytes of text were dropped, buffer was full]\n", (unsigned long)d); }
    if (conDropped) { uint32_t d = conDropped; conDropped = 0; Out.printf("[log: %lu replies to USB/WiFi were dropped, queue was full]\n", (unsigned long)d); }
    size_t n;
    while ((n = logRead(chunk, sizeof(chunk))) > 0) {
      Serial.write(chunk, n);
      if (logClient && logClient.connected()) logClient.write(chunk, n);
      stageAdd(chunk, n);
    }
    consoleService();
    flashService(now);
    if (now - lastExpireMs > LOG_EXPIRE_CHECK_MS) { lastExpireMs = now; expireOldLogs(); }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void logTaskStart() {
  conQ = xQueueCreate(TX_QUEUE_DEPTH, sizeof(ConsoleMsg));
  xTaskCreatePinnedToCore(logTask, "log", 10240, NULL, 1, NULL, 0);
}

void netBegin() {
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(NET_HOSTNAME);
  WiFi.setSleep(!WIFI_POWER_SAVE_OFF);   // false = radio never sleeps between packets
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Out.print("connecting to WiFi");
  uint32_t wifiStart = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - wifiStart < 10000) { Out.print('.'); delay(300); }
  wifiReady = (WiFi.status() == WL_CONNECTED);
  if (wifiReady) Out.println("\nWiFi connected (log, commands and wireless upload)");
  else           Out.println("\nWiFi NOT connected yet; it keeps retrying in the background. Driving does not depend on it");
}
