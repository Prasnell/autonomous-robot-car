#include "imu.h"
#include "config.h"
#include "netlog.h"
#include "encoders.h"
#include <Wire.h>
#include "esp32-hal-i2c.h"
#include <Preferences.h>

// LSM6DSOX registers (checked against Adafruit_LSM6DS / Adafruit_LSM6DSOX source, 2026-10-29)
#define REG_WHO_AM_I        0x0F
#define REG_CTRL1_XL        0x10
#define REG_CTRL2_G         0x11
#define REG_CTRL3_C         0x12   // bit 0 SW_RESET, bit 2 IF_INC (default 1), bit 6 BDU
#define REG_CTRL9_XL        0x18   // bit 1 I3C_disable
#define REG_OUTX_L_G        0x22   // X, Y, Z gyro, low byte first
#define REG_OUTX_L_A        0x28
#define WHO_AM_I_LSM6DSOX   0x6C
static const uint8_t IMU_ADDRS[] = { 0x6A, 0x6B };   // SA0 low / high

const char *imuStateNames[] = { "none", "init", "ok", "bad", "paused" };

// ---------------- I2C scan ----------------
static char foundText[64] = "none";

void i2cScan() {
  Wire.begin();                       // 100 kHz, as the ToF library starts it (its own begin() then returns at once)
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0 && n < (int)sizeof(foundText) - 6)
      n += snprintf(foundText + n, sizeof(foundText) - n, n ? ",0x%02X" : "0x%02X", a);
  }
  if (n == 0) strcpy(foundText, "none");
  Out.printf("I2C scan: %s (expect 0x33 ToF and the IMU at 0x6A or 0x6B)\n", foundText);
}

const char *i2cFound() { return foundText; }

// ---------------- register access: one short transaction each ----------------
// Straight through the ESP32 I2C HAL on Wire's bus (0), not through Wire. The HAL locks the bus for each
// transaction and reads into our own buffer. Wire.requestFrom() would not do: it releases the bus before the
// caller reads the bytes out of Wire's one receive buffer, and the ToF library reads its 32-byte chunks from
// that buffer with yield() between bytes. An IMU read landing in that gap would overwrite a ToF chunk.
static uint8_t addr = 0;

static bool readRegs(uint8_t reg, uint8_t *buf, uint8_t n) {
  size_t got = 0;
  return i2cWriteReadNonStop(0, addr, &reg, 1, buf, n, IMU_I2C_TIMEOUT_MS, &got) == ESP_OK && got == n;
}

static bool writeReg(uint8_t reg, uint8_t v) {
  uint8_t b[2] = { reg, v };
  return i2cWrite(0, addr, b, 2, IMU_I2C_TIMEOUT_MS) == ESP_OK;
}

// Find the chip, reset and configure it, check the mounting on the accelerometer. Short transactions with
// pauses between them, so the ToF keeps its frames when this runs again from the IMU task.
static bool configure(const char *&why) {
  addr = 0;
  for (uint8_t a : IMU_ADDRS) {
    uint8_t w = 0;
    addr = a;
    if (readRegs(REG_WHO_AM_I, &w, 1) && w == WHO_AM_I_LSM6DSOX) break;
    addr = 0;
  }
  if (!addr) { why = "absent"; return false; }
  uint8_t v = 0;
  if (!writeReg(REG_CTRL3_C, 0x01)) { why = "reads"; return false; }   // software reset
  for (int i = 0; i < 20; i++) { delay(1); if (readRegs(REG_CTRL3_C, &v, 1) && !(v & 0x01)) break; }
  if (!writeReg(REG_CTRL3_C, 0x44)                                      // BDU + IF_INC
      || !readRegs(REG_CTRL9_XL, &v, 1) || !writeReg(REG_CTRL9_XL, v | 0x02)   // I3C off (shared I2C bus)
      || !writeReg(REG_CTRL1_XL, IMU_ACCEL_CTRL1) || !writeReg(REG_CTRL2_G, IMU_GYRO_CTRL2)) {
    why = "reads"; return false;
  }
  delay(100);                         // gyro turn-on, and a few accelerometer samples
  if (!readRegs(REG_CTRL2_G, &v, 1) || v != IMU_GYRO_CTRL2) { why = "config"; return false; }
  uint8_t b[6];
  if (!readRegs(REG_OUTX_L_A, b, 6)) { why = "reads"; return false; }
  float g[3];
  for (int i = 0; i < 3; i++) g[i] = (int16_t)(b[2 * i + 1] << 8 | b[2 * i]) * IMU_G_PER_LSB;
  float up = IMU_UP_SIGN * g[IMU_UP_AXIS], fwd = IMU_FWD_SIGN * g[IMU_FWD_AXIS], left = IMU_LEFT_SIGN * g[IMU_LEFT_AXIS];
  Out.printf("IMU LSM6DSOX at 0x%02X: accel up %.2f g, front %.2f g, left %.2f g (mounting check: up 0.8 to 1.2, "
             "others under 0.3)\n", addr, up, fwd, left);
  if (up < 0.8f || up > 1.2f || fabsf(fwd) > 0.3f || fabsf(left) > 0.3f) { why = "mount"; return false; }
  return true;
}

// ---------------- shared state (IMU task writes, control loop reads) ----------------
static portMUX_TYPE imuMux = portMUX_INITIALIZER_UNLOCKED;
static ImuState state = IMU_NONE;
static const char *stateWhy = "boot";
static double yaw = 0;
static float rate = 0, bias = 0;
static bool biasValid = false;
static volatile bool pollOn = true, pollChanged = false;
static uint32_t fails = 0, saturated = 0, rdMaxUs = 0, rdN = 0;
static float scale = IMU_SCALE_DEFAULT;          // fw 2.4.3: IMU SCALE, read by the IMU task under imuMux
static Preferences iprefs;

static bool scaleOk(float s) { return isfinite(s) && s >= IMU_SCALE_MIN && s <= IMU_SCALE_MAX; }

static void scaleLoad() {
  iprefs.begin("imu", false);
  float s = iprefs.getFloat("gs", IMU_SCALE_DEFAULT);
  if (!scaleOk(s)) s = IMU_SCALE_DEFAULT;
  scale = s;
  Out.printf("IMU gyro scale %.4f (%s)\n", s, s == IMU_SCALE_DEFAULT ? "default" : "saved, IMU SCALE");
}

static void setState(ImuState s, const char *why) {
  portENTER_CRITICAL(&imuMux);
  state = s; stateWhy = why;
  portEXIT_CRITICAL(&imuMux);
}

void imuBegin() {
  scaleLoad();
#if IMU_ENABLE
  const char *why = "absent";
  if (configure(why)) {
    setState(IMU_INIT, "found");
    Out.printf("IMU ready, measuring the gyro bias: keep the car still for %d s\n", IMU_BIAS_BOOT_MS / 1000);
  } else {
    setState(why[0] == 'a' ? IMU_NONE : IMU_BAD, why);
    Out.printf("IMU NOT ready (%s): pose heading from the encoders. Tried again every %d s\n", why, IMU_RETRY_MS / 1000);
  }
#else
  setState(IMU_NONE, "disabled");
  Out.println("IMU disabled in config.h (IMU_ENABLE 0): pose heading from the encoders");
#endif
}

// One gyro read: the up axis only, deg/s with the mounting sign, timestamped at the middle of the transaction.
static bool readRate(float &dps, uint32_t &tUs) {
  uint8_t b[2];
  uint32_t t0 = micros();
  bool ok = readRegs(REG_OUTX_L_G + 2 * IMU_UP_AXIS, b, 2);
  uint32_t t1 = micros();
  portENTER_CRITICAL(&imuMux);
  if (t1 - t0 > rdMaxUs) rdMaxUs = t1 - t0;
  rdN++;
  if (!ok) fails++;
  portEXIT_CRITICAL(&imuMux);
  if (!ok) return false;
  int16_t raw = (int16_t)(b[1] << 8 | b[0]);
  if (raw >= 32700 || raw <= -32700) saturated++;
  dps = IMU_UP_SIGN * raw * IMU_GYRO_DPS_PER_LSB;
  tUs = t0 + (t1 - t0) / 2;
  return true;
}

// Mean and standard deviation of a still window
struct Win { uint32_t startMs, n; double sum, sq; };
static void winAdd(Win &w, float v, uint32_t now) {
  if (w.n == 0) { w.startMs = now; w.sum = w.sq = 0; }
  w.sum += v; w.sq += (double)v * v; w.n++;
}
static void winStats(const Win &w, float &mean, float &sd) {
  mean = w.sum / w.n;
  double var = w.sq / w.n - (double)mean * mean;
  sd = var > 0 ? sqrt(var) : 0;
}

static void imuTask(void *) {
  TickType_t wake = xTaskGetTickCount();
  uint32_t lastTry = millis(), lastCheck = millis(), lastMove = millis();
  int32_t lastL = lfCount, lastR = rfCount;
  uint8_t failRow = 0;
  bool havePrev = false;
  float prevRate = 0;
  uint32_t prevUs = 0;
  Win win = {};
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(IMU_PERIOD_MS));
    uint32_t now = millis();
    int32_t l = lfCount, r = rfCount;
    if (l != lastL || r != lastR) { lastL = l; lastR = r; lastMove = now; win.n = 0; }   // moving: drop the window
    bool still = now - lastMove >= IMU_STILL_MS;

    if (pollChanged) {
      pollChanged = false;
      havePrev = false; win.n = 0;
      if (!pollOn) setState(IMU_PAUSED, "poll_off");
      else if (addr) { setState(biasValid ? IMU_OK : IMU_INIT, "poll_on"); lastCheck = 0; }   // config checked at once
      else { setState(IMU_NONE, "poll_on"); lastTry = 0; }
    }
    ImuState s = state;
    if (s == IMU_PAUSED) continue;
    if (s == IMU_NONE || s == IMU_BAD) {
      if (now - lastTry < IMU_RETRY_MS) continue;
      lastTry = now;
      const char *why = "absent";
      if (configure(why)) {
        failRow = 0; havePrev = false; win.n = 0; lastCheck = millis();
        setState(biasValid ? IMU_OK : IMU_INIT, "recovered");
      } else if (s == IMU_BAD) {
        setState(IMU_BAD, why);
      }
      continue;
    }

    float dps; uint32_t tUs;
    if (!readRate(dps, tUs)) {
      if (++failRow >= IMU_FAIL_LIMIT) { setState(IMU_BAD, "reads"); havePrev = false; lastTry = now; }
      continue;
    }
    failRow = 0;
    if (now - lastCheck >= IMU_CHECK_MS) {           // a chip that reset itself has its gyro off again
      lastCheck = now;
      uint8_t c = 0;
      if (readRegs(REG_CTRL2_G, &c, 1) && c != IMU_GYRO_CTRL2) {
        setState(IMU_BAD, "config"); havePrev = false; lastTry = now;
        continue;
      }
    }

    if (s == IMU_INIT) {                             // boot bias: IMU_BIAS_BOOT_MS of quiet, still samples
      if (!still) continue;
      winAdd(win, dps, now);
      if (now - win.startMs >= IMU_BIAS_BOOT_MS) {
        float mean, sd;
        winStats(win, mean, sd);
        win.n = 0;
        if (sd < IMU_STILL_STD_DPS && fabsf(mean) < IMU_BIAS_MAX_DPS) {
          portENTER_CRITICAL(&imuMux);
          bias = mean; biasValid = true;
          portEXIT_CRITICAL(&imuMux);
          setState(IMU_OK, "bias_ready");
          Out.printf("[%lu] IMU gyro bias %.3f deg/s (sd %.3f): gyro heading in use\n", (unsigned long)now, mean, sd);
        } else {
          Out.printf("[%lu] IMU boot bias: not still (mean %.3f, sd %.3f deg/s), measuring again\n",
                     (unsigned long)now, mean, sd);
        }
      }
      continue;
    }

    // OK: integrate the bias-corrected rate times the saved scale (trapezoid, real timestamps). The bias is
    // measured and tracked on the raw rate below, so the scale never touches it.
    portENTER_CRITICAL(&imuMux);
    float c = (dps - bias) * scale;
    if (havePrev) yaw += 0.5 * (c + prevRate) * (double)(uint32_t)(tUs - prevUs) * 1e-6;
    rate = c;
    portEXIT_CRITICAL(&imuMux);
    prevRate = c; prevUs = tUs; havePrev = true;

    // Bias, re-measured slowly while the encoders show the car stopped
    if (!still) continue;
    winAdd(win, dps, now);
    if (now - win.startMs >= IMU_BIAS_WIN_MS) {
      float mean, sd;
      winStats(win, mean, sd);
      win.n = 0;
      if (sd < IMU_STILL_STD_DPS && fabsf(mean - bias) < IMU_BIAS_STEP_MAX_DPS) {
        portENTER_CRITICAL(&imuMux);
        bias += IMU_BIAS_GAIN * (mean - bias);
        portEXIT_CRITICAL(&imuMux);
      }
    }
  }
}

void imuTaskStart() {
#if IMU_ENABLE
  xTaskCreatePinnedToCore(imuTask, "imu", 4096, NULL, IMU_TASK_PRIO, NULL, 0);
#endif
}

// ---------------- control loop side ----------------
ImuState imuState() { return state; }
const char *imuWhy() { return stateWhy; }
bool imuHealthy() { return state == IMU_OK; }
uint8_t imuAddr() { return addr; }
uint32_t imuSaturated() { return saturated; }

double imuYaw() {
  portENTER_CRITICAL(&imuMux);
  double y = yaw;
  portEXIT_CRITICAL(&imuMux);
  return y;
}

float imuRate() {
  portENTER_CRITICAL(&imuMux);
  float v = rate;
  portEXIT_CRITICAL(&imuMux);
  return v;
}

float imuBias() {
  portENTER_CRITICAL(&imuMux);
  float v = bias;
  portEXIT_CRITICAL(&imuMux);
  return v;
}

uint32_t imuFails() {
  portENTER_CRITICAL(&imuMux);
  uint32_t v = fails;
  portEXIT_CRITICAL(&imuMux);
  return v;
}

void imuPoll(bool on) {
  if (on == pollOn) return;
  pollOn = on;
  pollChanged = true;
}

float imuScale() {
  portENTER_CRITICAL(&imuMux);
  float v = scale;
  portEXIT_CRITICAL(&imuMux);
  return v;
}

bool imuSetScale(float s) {
  if (!scaleOk(s)) return false;
  iprefs.putFloat("gs", s);
  portENTER_CRITICAL(&imuMux);
  scale = s;
  portEXIT_CRITICAL(&imuMux);
  Out.printf("IMU gyro scale %.4f saved\n", s);
  return true;
}

void imuTakeStats(uint32_t &maxUs, uint32_t &n) {
  portENTER_CRITICAL(&imuMux);
  maxUs = rdMaxUs; n = rdN;
  rdMaxUs = 0; rdN = 0;
  portEXIT_CRITICAL(&imuMux);
}
