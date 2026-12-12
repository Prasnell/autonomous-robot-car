/*
  Stage 02 measurement tool (S0). Drives one short, fixed test and logs what the encoders saw.
  Not the V2.1 firmware. Same pins, same motor direction fix and same WiFi log as step 07.

  Commands (USB serial monitor 115200, or: nc robotcar.local 23). End each with Enter.
    r <pwm> <ms>        straight forward run, then brake, then log the coast until the wheels stop
    s <pwm> <ms> <l|r>  spin in place left or right, then brake, then log the coast
    g                   print the raw 8x8 ToF grid in mm (row 0 at the top, row 7 faces the floor)
    z                   zero the encoder counters
    e                   print the encoder counters
    x                   abort a run (also brakes)
    h                   help

  Safety: ms is capped at 3000. Forward runs stop by themselves if the ToF center reads under 150 mm
  or the ToF stops updating (Tier 0, same as step 07). Always: clear floor ahead, hand near the E-stop.

  Needs jev_secrets.h (WIFI_SSID, WIFI_PASS, OTA_PASSWORD). Copy it from the step 07 sketch
  folder into this folder. It is gitignored and must never be committed.
*/
#include "DFRobot_MatrixLidar.h"
#include <WiFi.h>
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <stdarg.h>
#include "jev_secrets.h"
#ifndef OTA_PASSWORD
#error "OTA_PASSWORD is not defined: add  #define OTA_PASSWORD \"your own password\"  to jev_secrets.h. There is no default."
#endif

#define TOF_ADDR            0x33
#define IGNORE_BOTTOM_ROWS  1
#define FAR_MM              4000
#define HARD_STOP_MM        150
#define STALE_FRAME_MS      250

#define L_IN1 25
#define L_IN2 26
#define R_IN1 27
#define R_IN2 14
#define PWM_FREQ 20000
#define PWM_BITS 8
#define R_SIDE_INVERTED 1

#define ENC_LF_A 34
#define ENC_LF_B 35
#define ENC_RF_A 36
#define ENC_RF_B 39

#define MAX_RUN_MS      3000
#define SAMPLE_MS       20
#define COAST_MAX_MS    1500
#define COAST_IDLE_MS   250
#define MAX_SAMPLES     320
#define SPEED_FROM_MS   500    // speed is measured from this time into the run, after the start-up ramp

#define NET_HOSTNAME "robotcar"

// Type first, so the Arduino IDE's auto-generated prototypes can see it.
struct Sample { uint16_t t; int32_t lf; int32_t rf; uint16_t tof; uint8_t phase; };

volatile int32_t lfCount = 0, rfCount = 0;
void IRAM_ATTR lfA_isr() { lfCount += digitalRead(ENC_LF_B) ? -1 : 1; }
void IRAM_ATTR rfA_isr() { rfCount += digitalRead(ENC_RF_B) ? -1 : 1; }

Preferences prefs;
float  ticksPerDeg = 0;
int8_t encSignL = 1, encSignR = 1;

DFRobot_MatrixLidar_I2C tof(TOF_ADDR);
portMUX_TYPE frameMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint16_t tofMin = FAR_MM;
uint16_t tofGrid[64];
volatile uint32_t frameMs = 0;

WiFiServer logServer(23);
WiFiClient logClient;
bool netStarted = false;

Sample samples[MAX_SAMPLES];
uint16_t nSamples = 0;
uint16_t runNo = 0;

// ---------- output to USB and the WiFi client ----------
void outf(const char *fmt, ...) {
  char b[220];
  va_list ap; va_start(ap, fmt); vsnprintf(b, sizeof(b), fmt, ap); va_end(ap);
  Serial.print(b);
  if (logClient && logClient.connected()) logClient.print(b);
}

// ---------- motors ----------
void setSide(uint8_t in1, uint8_t in2, int speed, bool brake) {
  speed = constrain(speed, -255, 255);
  if (brake)          { ledcWrite(in1, 255);   ledcWrite(in2, 255); }
  else if (speed > 0) { ledcWrite(in1, speed); ledcWrite(in2, 0); }
  else if (speed < 0) { ledcWrite(in1, 0);     ledcWrite(in2, -speed); }
  else                { ledcWrite(in1, 0);     ledcWrite(in2, 0); }
}
void drive(int left, int right) {
  setSide(L_IN1, L_IN2, left, false);
  setSide(R_IN1, R_IN2, R_SIDE_INVERTED ? -right : right, false);
}
void brakeNow() {
  setSide(L_IN1, L_IN2, 0, true);
  setSide(R_IN1, R_IN2, 0, true);
}

// ---------- ToF (core 0), bottom row ignored like step 07 ----------
void sensorTask(void *) {
  uint16_t buf[64];
  for (;;) {
    if (tof.getAllData(buf) == 0) {
      uint16_t m = FAR_MM;
      for (uint8_t row = 0; row < 8 - IGNORE_BOTTOM_ROWS; row++) {
        for (uint8_t col = 0; col < 8; col++) {
          uint16_t v = buf[row * 8 + col];
          if (v == 0 || v > FAR_MM) v = FAR_MM;
          if (v < m) m = v;
        }
      }
      portENTER_CRITICAL(&frameMux);
      tofMin = m; frameMs = millis();
      memcpy(tofGrid, buf, sizeof(buf));
      portEXIT_CRITICAL(&frameMux);
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ---------- network ----------
void netService() {
  if (WiFi.status() != WL_CONNECTED) return;
  if (!netStarted) {
    logServer.begin();
    logServer.setNoDelay(true);
    ArduinoOTA.setHostname(NET_HOSTNAME);
    ArduinoOTA.setPassword(OTA_PASSWORD);
    ArduinoOTA.begin();
    netStarted = true;
    outf("NET: %s port 23 | OTA host %s.local\n", WiFi.localIP().toString().c_str(), NET_HOSTNAME);
  }
  ArduinoOTA.handle();
  WiFiClient nc = logServer.accept();
  if (nc) { logClient.stop(); logClient = nc; logClient.setNoDelay(true); outf("NET: client connected. h for help\n"); }
}

// ---------- input: one character at a time from USB or the WiFi client ----------
int readChar() {
  if (Serial.available()) return Serial.read();
  if (logClient && logClient.connected() && logClient.available()) {
    int c = logClient.read();
    if (c == 0xFF) { logClient.read(); logClient.read(); return -1; }   // telnet negotiation
    return c;
  }
  return -1;
}
bool abortRequested() {
  int c;
  while ((c = readChar()) >= 0) if (c == 'x' || c == 'X') return true;
  return false;
}

int32_t lfNow() { return encSignL * lfCount; }
int32_t rfNow() { return encSignR * rfCount; }

// ---------- one measured run ----------
// kind: 'r' straight forward, 's' spin. dir: 'l' or 'r' (spin only).
void runTest(char kind, int pwm, int ms, char dir) {
  pwm = constrain(pwm, 0, 255);
  ms  = constrain(ms, 100, MAX_RUN_MS);
  runNo++;
  nSamples = 0;
  const char *why = "time";
  uint32_t age;
  portENTER_CRITICAL(&frameMux); age = millis() - frameMs; portEXIT_CRITICAL(&frameMux);
  if (kind == 'r' && (age > STALE_FRAME_MS || tofMin < HARD_STOP_MM)) {
    outf("RUN %u REFUSED: ToF stale or something within %d mm\n", runNo, HARD_STOP_MM);
    return;
  }
  int32_t lf0 = lfNow(), rf0 = rfNow();
  outf("RUN %u kind=%c pwm=%d ms=%d dir=%c start_tof=%u\n", runNo, kind, pwm, ms, kind == 's' ? dir : '-', (unsigned)tofMin);
  delay(300);

  uint32_t t0 = millis(), nextS = t0;
  uint32_t brakeT = 0;
  int32_t  lastLf = 0, lastRf = 0;
  uint32_t lastMoveT = 0;
  uint8_t  phase = 0;                    // 0 driving, 1 coasting
  if (kind == 'r') drive(pwm, pwm);
  else if (dir == 'l') drive(-pwm, pwm);
  else                 drive(pwm, -pwm);

  for (;;) {
    uint32_t now = millis();
    uint16_t tofNow; uint32_t fAge;
    portENTER_CRITICAL(&frameMux); tofNow = tofMin; fAge = now - frameMs; portEXIT_CRITICAL(&frameMux);
    if (phase == 0) {
      bool stop = false;
      if (abortRequested())                                    { why = "abort";  stop = true; }
      else if (kind == 'r' && tofNow < HARD_STOP_MM)           { why = "tier0";  stop = true; }
      else if (kind == 'r' && fAge > STALE_FRAME_MS)           { why = "stale";  stop = true; }
      else if (now - t0 >= (uint32_t)ms)                       { why = "time";   stop = true; }
      if (stop) { brakeNow(); phase = 1; brakeT = now; lastMoveT = now; lastLf = lfNow() - lf0; lastRf = rfNow() - rf0; }
    } else {
      int32_t l = lfNow() - lf0, r = rfNow() - rf0;
      if (l != lastLf || r != lastRf) { lastMoveT = now; lastLf = l; lastRf = r; }
      if (now - lastMoveT >= COAST_IDLE_MS || now - brakeT >= COAST_MAX_MS) break;
    }
    if (now >= nextS && nSamples < MAX_SAMPLES) {
      Sample &s = samples[nSamples++];
      s.t = (uint16_t)(now - t0); s.lf = lfNow() - lf0; s.rf = rfNow() - rf0; s.tof = tofNow; s.phase = phase;
      nextS += SAMPLE_MS;
    }
    delay(1);
  }
  brakeNow();

  // Summary. Drive end = the last sample taken before the brake.
  int32_t lfDrive = 0, rfDrive = 0; uint16_t tDrive = 0;
  int32_t lfA = 0, rfA = 0; uint16_t tA = 0; bool haveA = false;
  for (uint16_t i = 0; i < nSamples; i++) {
    if (samples[i].phase == 0) { lfDrive = samples[i].lf; rfDrive = samples[i].rf; tDrive = samples[i].t; }
    if (!haveA && samples[i].t >= SPEED_FROM_MS && samples[i].phase == 0) { lfA = samples[i].lf; rfA = samples[i].rf; tA = samples[i].t; haveA = true; }
  }
  int32_t lfTot = lfNow() - lf0, rfTot = rfNow() - rf0;
  outf("END stop=%s drive_ms=%u\n", why, (unsigned)tDrive);
  outf("TICKS at_brake L=%ld R=%ld | total_after_coast L=%ld R=%ld | coast L=%ld R=%ld\n",
       (long)lfDrive, (long)rfDrive, (long)lfTot, (long)rfTot, (long)(lfTot - lfDrive), (long)(rfTot - rfDrive));
  if (haveA && tDrive > tA + 200) {
    float secs = (tDrive - tA) / 1000.0f;
    outf("STEADY from %u to %u ms: L=%.1f R=%.1f ticks/s\n", tA, tDrive, (lfDrive - lfA) / secs, (rfDrive - rfA) / secs);
  } else {
    outf("STEADY not measurable (run shorter than %d ms plus 200)\n", SPEED_FROM_MS);
  }
  if (kind == 's') {
    if (ticksPerDeg > 0) {
      float degDrive = ((lfDrive - rfDrive) * 0.5f) / ticksPerDeg;
      float degTot   = ((lfTot   - rfTot)   * 0.5f) / ticksPerDeg;
      outf("YAW at_brake=%.1f total=%.1f deg (%.2f ticks/deg from the saved calibration; sign: positive = turned toward the commanded side)\n",
           fabsf(degDrive), fabsf(degTot), ticksPerDeg);
      if (haveA && tDrive > tA + 200) {
        float dA = ((lfA - rfA) * 0.5f) / ticksPerDeg;
        outf("YAW_RATE steady=%.1f deg/s\n", fabsf(degDrive - dA) / ((tDrive - tA) / 1000.0f));
      }
    } else {
      outf("YAW no saved calibration on this board; ticks only\n");
    }
  }
  outf("CSV run,t_ms,phase,lf,rf,tof_mm\n");
  for (uint16_t i = 0; i < nSamples; i++)
    outf("%u,%u,%u,%ld,%ld,%u\n", runNo, samples[i].t, samples[i].phase, (long)samples[i].lf, (long)samples[i].rf, samples[i].tof);
  outf("RUN %u DONE\n", runNo);
}

// Raw grid, no bottom-row filter, so a blocked zone shows up wherever it is.
void printGrid() {
  uint16_t g[64];
  portENTER_CRITICAL(&frameMux); memcpy(g, tofGrid, sizeof(g)); portEXIT_CRITICAL(&frameMux);
  outf("GRID mm (0 = no target, 4000 cap). Columns 0..7 = left..right\n");
  for (uint8_t row = 0; row < 8; row++) {
    char line[80]; int n = snprintf(line, sizeof(line), "row %u:", row);
    for (uint8_t col = 0; col < 8; col++) n += snprintf(line + n, sizeof(line) - n, " %5u", g[row * 8 + col]);
    outf("%s\n", line);
  }
}

void printHelp() {
  outf("Stage 02 measure tool\n");
  outf("  r <pwm> <ms>        straight run (ms max %d)\n", MAX_RUN_MS);
  outf("  s <pwm> <ms> <l|r>  spin in place\n");
  outf("  g ToF grid | z zero encoders | e print encoders | x abort | h help\n");
}

void handleLine(char *line) {
  char cmd = 0; int a = 0, b = 0; char d = 'l';
  int n = sscanf(line, " %c %d %d %c", &cmd, &a, &b, &d);
  if (n < 1) return;
  if (cmd == 'h' || cmd == 'H') printHelp();
  else if (cmd == 'g') printGrid();
  else if (cmd == 'z') { lfCount = 0; rfCount = 0; outf("encoders zeroed\n"); }
  else if (cmd == 'e') outf("enc L=%ld R=%ld (after the saved sign correction) tof_min=%u\n", (long)lfNow(), (long)rfNow(), (unsigned)tofMin);
  else if (cmd == 'r' && n >= 3) runTest('r', a, b, '-');
  else if (cmd == 's' && n >= 3) runTest('s', a, b, (d == 'r' || d == 'R') ? 'r' : 'l');
  else if (cmd != 'x') outf("unknown command, h for help\n");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  outf("==== S0 measure boot ====\n");
  pinMode(ENC_LF_A, INPUT); pinMode(ENC_LF_B, INPUT);
  pinMode(ENC_RF_A, INPUT); pinMode(ENC_RF_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(ENC_LF_A), lfA_isr, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RF_A), rfA_isr, RISING);
  prefs.begin("car", true);                       // read only: the step 07 calibration
  ticksPerDeg = prefs.getFloat("tpd", 0);
  encSignL = prefs.getChar("sl", 1);
  encSignR = prefs.getChar("sr", 1);
  prefs.end();
  outf("saved calibration: %.3f ticks/deg, signs L=%d R=%d\n", ticksPerDeg, encSignL, encSignR);

  ledcAttach(L_IN1, PWM_FREQ, PWM_BITS);
  ledcAttach(L_IN2, PWM_FREQ, PWM_BITS);
  ledcAttach(R_IN1, PWM_FREQ, PWM_BITS);
  ledcAttach(R_IN2, PWM_FREQ, PWM_BITS);
  brakeNow();

  while (tof.begin() != 0) { outf("tof begin error, retrying\n"); delay(500); }
  while (tof.setRangingMode(eMatrix_8X8) != 0) { outf("tof init error, retrying\n"); delay(1000); }
  outf("tof ready\n");
  xTaskCreatePinnedToCore(sensorTask, "tof", 4096, NULL, 1, NULL, 0);

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(NET_HOSTNAME);
  WiFi.setSleep(false);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  delay(500);
  printHelp();
}

void loop() {
  netService();
  static char line[40]; static uint8_t len = 0;
  int c;
  while ((c = readChar()) >= 0) {
    if (c == '\n' || c == '\r') {
      if (len) { line[len] = 0; handleLine(line); len = 0; }
    } else if (len < sizeof(line) - 1) {
      line[len++] = (char)c;
    }
  }
  delay(5);
}
