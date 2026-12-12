#include "tof.h"
#include "config.h"
#include "netlog.h"
#include "timing.h"
#include "DFRobot_MatrixLidar.h"

// ---------------- Sensor task -> control loop hand-off ----------------
static DFRobot_MatrixLidar_I2C tof(TOF_ADDR);
static portMUX_TYPE frameMux = portMUX_INITIALIZER_UNLOCKED;
static uint16_t sharedBuf[64];
static volatile uint32_t frameMs = 0;
static volatile uint32_t frameSeq = 0;
static volatile uint32_t readDurMs = 0;
volatile uint32_t readFails = 0;

static void sensorTask(void *) {
  uint16_t local[64];
  for (;;) {
    uint32_t t0 = millis();
    if (tof.getAllData(local) == 0) {
      uint32_t now = millis();
      portENTER_CRITICAL(&frameMux);
      memcpy(sharedBuf, local, sizeof(local));
      frameMs = now;
      readDurMs = now - t0;
      frameSeq++;
      portEXIT_CRITICAL(&frameMux);
    } else {
      readFails++;
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ---------------- Perception (filtered grid) ----------------
uint16_t colMin[8];
uint16_t lastFrame[64];
uint16_t minFiltered = 0, leftClear = 0, centerClear = 0, rightClear = 0;
uint8_t  zeroCount = 0;
uint32_t frameAgeMs = 0xFFFFFFFF;
uint32_t frameCount = 0;

// The bottom-row filter runs here, once, before Tier 0 or steering touch the data.
static void processFrame(const uint16_t *buf) {
  memcpy(lastFrame, buf, sizeof(lastFrame));
  frameCount++;
  zeroCount = 0;
  for (uint8_t c = 0; c < 8; c++) colMin[c] = FAR_MM;

  for (uint8_t row = 0; row < 8 - IGNORE_BOTTOM_ROWS; row++) {
    for (uint8_t col = 0; col < 8; col++) {
      uint16_t v = buf[row * 8 + col];
      if (v == 0) { zeroCount++; v = ZERO_MEANS_FAR ? FAR_MM : 0; }
      if (v > FAR_MM) v = FAR_MM;
      uint8_t c = SWAP_LR ? (7 - col) : col;
      if (v < colMin[c]) colMin[c] = v;
    }
  }

  uint32_t lSum = 0, rSum = 0;
  centerClear = minFiltered = FAR_MM;
  for (uint8_t c = 0; c < 8; c++) {
    if (c <= 3) lSum += colMin[c]; else rSum += colMin[c];
    if (c >= 2 && c <= 5 && colMin[c] < centerClear) centerClear = colMin[c];
    if (colMin[c] < minFiltered) minFiltered = colMin[c];
  }
  leftClear  = lSum / 4;
  rightClear = rSum / 4;
}

uint16_t colRangeMin(uint8_t first, uint8_t last) {
  uint16_t m = FAR_MM;
  for (uint8_t c = first; c <= last && c < 8; c++) if (colMin[c] < m) m = colMin[c];
  return m;
}

void tofUpdate(uint32_t now) {
  static uint32_t lastSeq = 0;
  uint16_t buf[64];
  static uint32_t lastFMs = 0;
  uint32_t seq, fMs, dur;
  portENTER_CRITICAL(&frameMux);
  seq = frameSeq; fMs = frameMs; dur = readDurMs;
  if (seq != lastSeq) memcpy(buf, sharedBuf, sizeof(buf));
  portEXIT_CRITICAL(&frameMux);

  if (seq != lastSeq) {
    processFrame(buf);
    if (lastSeq != 0) timingTofFrame(dur, fMs - lastFMs);   // stage 04: read time and the gap between frames
    lastSeq = seq; lastFMs = fMs;
  }
  frameAgeMs = (fMs == 0) ? 0xFFFFFFFF : now - fMs;
  timingTofAge(frameAgeMs);
}

void tofBegin() {
  while (tof.begin() != 0) { Out.println("begin error, retrying"); delay(500); }
  Out.println("begin success");
  while (tof.setRangingMode(eMatrix_8X8) != 0) { Out.println("init error, retrying"); delay(1000); }
  Out.println("init success (the library pauses ~5 s here)");
}

void tofTaskStart() {
  xTaskCreatePinnedToCore(sensorTask, "tof", 4096, NULL, 1, NULL, 0);
}
