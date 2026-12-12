// Log output (RAM ring -> USB, WiFi client, flash files), WiFi log server and wireless upload. Step 07b's code.
// Everything here except Out and the request flags runs on the log task, core 0.
#pragma once
#include <Arduino.h>

// Out.print/println/printf only copy text into a RAM ring buffer, so the control loop is never
// slowed by USB, WiFi or flash. The log task empties the ring to all three.
class LogOut : public Print {
 public:
  size_t write(uint8_t c) override { return write(&c, 1); }
  size_t write(const uint8_t *b, size_t n) override;
};
extern LogOut Out;

extern volatile bool otaBusy;                          // set during a wireless upload; the control loop holds the motors
extern volatile bool dumpReq, listReq, clearReq;       // d / l / x console commands, served by the log task
extern bool wifiReady;

void netBegin();                                       // WiFi connect (waits up to 10 s, then keeps retrying in the background)
void logTaskStart();                                   // starts the log task on core 0

// Bytes typed over the WiFi connection, read by the comm task.
bool netInAvail();
uint8_t netInRead();

// One protocol line to the USB port or the WiFi client only (not to the log). Sent by the log task after
// the log text queued so far, so it never lands in the middle of a log line. Returns false if the queue is full.
bool consoleSend(uint8_t port, const char *line);
