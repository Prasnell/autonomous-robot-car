#include "comm.h"
#include "netlog.h"

struct PiMsg { char text[LINE_MAX_CHARS + 8]; };
static QueueHandle_t inQ = NULL, piQ = NULL;
static volatile uint32_t inDropped = 0, piDropped = 0;

struct LineBuf { char text[LINE_MAX_CHARS + 1]; uint16_t len; bool overflow; };
static LineBuf bufs[3];

const char *portName(uint8_t port) {
  return port == PORT_PI ? "PI" : port == PORT_NET ? "NET" : "USB";
}

// One byte from a port. "\n" ends a line, "\r" is ignored. Empty lines are dropped.
static void feedByte(uint8_t port, uint8_t ch) {
  LineBuf &b = bufs[port];
  if (ch == '\r') return;
  if (ch == '\n') {
    if (b.len > 0 || b.overflow) {
      InLine l;
      l.port = port; l.overflow = b.overflow; l.ms = millis();
      memcpy(l.text, b.text, b.len); l.text[b.len] = '\0';
      if (xQueueSend(inQ, &l, 0) != pdTRUE) inDropped = inDropped + 1;
    }
    b.len = 0; b.overflow = false;
    return;
  }
  if (b.len < LINE_MAX_CHARS) b.text[b.len++] = (char)ch;
  else b.overflow = true;
}

static void commTask(void *) {
  PiMsg m;
  for (;;) {
    while (Serial.available())  feedByte(PORT_USB, (uint8_t)Serial.read());
    while (Serial2.available()) feedByte(PORT_PI,  (uint8_t)Serial2.read());
    while (netInAvail())        feedByte(PORT_NET, netInRead());
    while (xQueueReceive(piQ, &m, 0) == pdTRUE) { Serial2.print(m.text); Serial2.write('\n'); }
    if (inDropped) { uint32_t d = inDropped; inDropped = 0; Out.printf("[comm: %lu received lines dropped, queue was full]\n", (unsigned long)d); }
    if (piDropped) { uint32_t d = piDropped; piDropped = 0; Out.printf("[comm: %lu lines to the Pi dropped, queue was full]\n", (unsigned long)d); }
    vTaskDelay(1);
  }
}

void commBegin() {
  inQ = xQueueCreate(CMD_QUEUE_DEPTH, sizeof(InLine));
  piQ = xQueueCreate(TX_QUEUE_DEPTH, sizeof(PiMsg));
  Serial2.setRxBufferSize(PI_RX_BUF_BYTES);
  Serial2.begin(PI_BAUD, SERIAL_8N1, PI_RX_PIN, PI_TX_PIN);
  xTaskCreatePinnedToCore(commTask, "comm", 6144, NULL, 2, NULL, 0);
}

bool commPopLine(InLine &out) {
  return inQ && xQueueReceive(inQ, &out, 0) == pdTRUE;
}

void sendTo(uint8_t port, const char *line) {
  if (port != PORT_PI) { consoleSend(port, line); return; }
  if (!piQ) return;
  PiMsg m;
  strncpy(m.text, line, sizeof(m.text) - 1); m.text[sizeof(m.text) - 1] = '\0';
  if (xQueueSend(piQ, &m, 0) != pdTRUE) piDropped = piDropped + 1;
}
