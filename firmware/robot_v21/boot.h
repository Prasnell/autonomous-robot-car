// fw 2.4.8: why the ESP32 started, recorded as early as possible. bootRecord() runs in setup() straight after
// motorsBegin(), before Serial, WiFi or the log task: it writes the reset reason into NVS (Preferences "boot"), so a
// boot that dies within a second still leaves its reason, and the record survives a power cut. The flash log's
// "BOOT" line (written to flash only at the first log flush, about 1.5 s in) and HELLO rst= boot= report it.
#pragma once
#include <Arduino.h>

void bootRecord();                     // setup(), right after motorsBegin()
const char *bootReasonName();          // this boot: poweron, ext, sw, panic, int_wdt, task_wdt, wdt, brownout, ...
uint32_t bootCount();                  // boots recorded in NVS, this one included
void bootReport();                     // the boot log line: count, reason, the previous BOOT_HISTORY reasons
