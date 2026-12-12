#include "boot.h"
#include "config.h"
#include "netlog.h"
#include <Preferences.h>
#include <esp_system.h>

static esp_reset_reason_t reason = ESP_RST_UNKNOWN;
static uint32_t count = 0;
static uint8_t hist[BOOT_HISTORY];          // reset reasons, oldest first, this boot last
static uint8_t histN = 0;

static const char *nameOf(uint8_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "poweron";
    case ESP_RST_EXT:       return "ext";
    case ESP_RST_SW:        return "sw";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "int_wdt";
    case ESP_RST_TASK_WDT:  return "task_wdt";
    case ESP_RST_WDT:       return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_SDIO:      return "sdio";
    default:                return "unknown";
  }
}

void bootRecord() {
  reason = esp_reset_reason();
  Preferences p;
  if (!p.begin("boot", false)) return;
  count = p.getUInt("n", 0) + 1;
  histN = (uint8_t)min((size_t)BOOT_HISTORY, p.getBytesLength("h"));
  if (histN) p.getBytes("h", hist, histN);
  if (histN == BOOT_HISTORY) { memmove(hist, hist + 1, BOOT_HISTORY - 1); histN--; }
  hist[histN++] = (uint8_t)reason;
  p.putUInt("n", count);
  p.putBytes("h", hist, histN);
  p.end();
}

const char *bootReasonName() { return nameOf((uint8_t)reason); }
uint32_t bootCount() { return count; }

void bootReport() {
  char prev[BOOT_HISTORY * 10 + 8] = "";
  size_t n = 0;
  for (uint8_t i = 0; i + 1 < histN && n < sizeof(prev) - 12; i++)
    n += snprintf(prev + n, sizeof(prev) - n, "%s%s", i ? "," : "", nameOf(hist[i]));
  Out.printf("==== BOOT %lu, reset reason %d (%s); earlier boots, oldest first: %s ====\n", (unsigned long)count,
             (int)reason, bootReasonName(), n ? prev : "none recorded");
}
