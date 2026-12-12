// Comm task (core 0): assembles lines from USB, UART2 (the Pi) and the WiFi connection and queues them for the
// control loop; owns UART2 output. The control loop parses and executes (commands.cpp), so all robot state stays on core 1.
#pragma once
#include <Arduino.h>
#include "config.h"

enum Port : uint8_t { PORT_USB = 0, PORT_PI = 1, PORT_NET = 2 };

struct InLine {
  uint8_t  port;
  bool     overflow;                 // longer than LINE_MAX_CHARS: text holds the start only
  uint32_t ms;                       // millis() when the line ended
  char     text[LINE_MAX_CHARS + 1];
};

void commBegin();                    // UART2, queues, comm task
bool commPopLine(InLine &out);       // control loop: next received line, if any
void sendTo(uint8_t port, const char *line);   // one protocol line, without "\n", to one port only
const char *portName(uint8_t port);
