// fw 2.4.8: the motor failsafe (failsafe.h). Why: on 2026-12-06 the ESP32 stopped answering twice while the car spun
// at full power (runs 20261206-090000-demo, 20261206-090200-s06floor). Every stop in the firmware (Tier 0, the
// heartbeat watchdog, STOP, the command timeouts) is code in loop(); with the loop not running none of them can act.
// This file adds two stops that do not need the loop:
//   - a hardware-timer interrupt, attached from a task on core 0 so it fires even if core 1 is stuck with its own
//     interrupts off, counts FAILSAFE_TICK_MS ticks in which loop() did not run; at FAILSAFE_STALL_MS it routes the
//     four motor pins away from the PWM unit to plain GPIO, driven LOW (both drivers coast). Ticks, not time: while
//     a flash write holds both cores the interrupt waits too, so a long flash stall is not mistaken for a hang.
//   - the task watchdog on the loop task (LOOP_WDT_MS): its interrupt forces the pins LOW
//     (esp_task_wdt_isr_user_handler below), then the ESP32 panics and reboots (reset reason task_wdt).
// A reset or a boot then leaves the inputs to the drivers' pull-downs, which is safe since R_IN2 left GPIO 14.
#include "failsafe.h"
#include "config.h"
#include "motors.h"
#include <esp_task_wdt.h>
#include "soc/gpio_struct.h"
#include "soc/gpio_sig_map.h"

static volatile uint32_t beat = 0;          // loop() runs counted
static volatile bool     armed = false;     // set by the first beat: setup() is not watched
static volatile bool     tripped = false;
static volatile uint32_t trips = 0;
static uint32_t seenBeat = 0;               // interrupt only, except in failsafeRecover() while tripped
static uint16_t staleTicks = 0;             // ditto
static uint32_t lastBeatMs = 0, stallMs = 0;
static hw_timer_t *timer = nullptr;
static bool wdtOn = false;

static DRAM_ATTR const uint8_t PINS[4] = { L_IN1, L_IN2, R_IN1, R_IN2 };   // in RAM: the watchdog interrupt may run with the flash cache off
static const uint16_t STALL_TICKS = (FAILSAFE_STALL_MS + FAILSAFE_TICK_MS - 1) / FAILSAFE_TICK_MS;

// Register writes only: no locks, no flash, safe in any interrupt and in the watchdog's.
void IRAM_ATTR failsafeForceOff() {
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t pin = PINS[i];
    if (pin < 32) { GPIO.out_w1tc = 1UL << pin; GPIO.enable_w1ts = 1UL << pin; }
    else          { GPIO.out1_w1tc.val = 1UL << (pin - 32); GPIO.enable1_w1ts.val = 1UL << (pin - 32); }
    GPIO.func_out_sel_cfg[pin].val = SIG_GPIO_OUT_IDX;   // plain GPIO output (the LOW above), not the PWM signal
  }
}

static void IRAM_ATTR onTick() {
  if (!armed || tripped) return;
  uint32_t b = beat;
  if (b != seenBeat) { seenBeat = b; staleTicks = 0; return; }
  if (++staleTicks < STALL_TICKS) return;
  failsafeForceOff();
  tripped = true;
  trips = trips + 1;
}

// The task watchdog's interrupt, just before it panics: the pins go LOW before the panic handler prints and reboots.
extern "C" void IRAM_ATTR esp_task_wdt_isr_user_handler(void) { failsafeForceOff(); }

static void timerSetupTask(void *) {        // on core 0: the timer's interrupt is allocated on the calling core
  timer = timerBegin(1000000);              // 1 MHz
  if (timer) {
    timerAttachInterrupt(timer, onTick);
    timerAlarm(timer, FAILSAFE_TICK_MS * 1000ULL, true, 0);
  }
  vTaskDelete(NULL);
}

void failsafeBegin() {
  xTaskCreatePinnedToCore(timerSetupTask, "fsTimer", 3072, NULL, 3, NULL, 0);
  // The task watchdog: Arduino starts it (5 s, panic, idle task of core 0). Only the loop task is watched here, at
  // LOOP_WDT_MS: the idle task is left out, so a long flash format on core 0 at first boot cannot reboot the car.
  esp_task_wdt_config_t cfg = { .timeout_ms = LOOP_WDT_MS, .idle_core_mask = 0, .trigger_panic = true };
  esp_err_t e = esp_task_wdt_reconfigure(&cfg);
  if (e == ESP_ERR_INVALID_STATE) e = esp_task_wdt_init(&cfg);
  wdtOn = (e == ESP_OK) && esp_task_wdt_add(NULL) == ESP_OK;   // setup() runs on the loop task
  lastBeatMs = millis();
}

void failsafeBeat() {
  uint32_t now = millis();
  if (tripped && stallMs == 0) stallMs = now - lastBeatMs;
  lastBeatMs = now;
  beat = beat + 1;
  armed = true;
  if (wdtOn) esp_task_wdt_reset();
}

bool failsafeTripped() { return tripped; }
uint32_t failsafeStallMs() { return stallMs; }
uint32_t failsafeTrips() { return trips; }

void failsafeRecover() {
  motorsReattach();
  staleTicks = 0; seenBeat = beat; stallMs = 0;
  tripped = false;                          // last: the interrupt is idle while tripped
}
