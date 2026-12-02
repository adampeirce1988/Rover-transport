// Stand-in for Arduino.h so `make test` can run on a PC.
// The ESP32 and Mega builds use the real Arduino core instead of this file.
#pragma once

#include <stddef.h>
#include <stdint.h>

#ifndef SERIAL_8N1
#define SERIAL_8N1 0x800001c
#endif

// Tests move this clock. micros() on a board is the real one.
extern uint32_t g_test_micros;
inline uint32_t micros() { return g_test_micros; }

class Print {
 public:
  virtual ~Print() {}
  virtual size_t write(uint8_t data) = 0;
  virtual void flush() {}
};

class Stream : public Print {
 public:
  virtual ~Stream() {}
  virtual int available() = 0;
  virtual int read() = 0;
  virtual int peek() { return -1; }
};

// Enough of HardwareSerial for RoverLink::begin / update.
class HardwareSerial : public Stream {
 public:
  bool begun;
  unsigned long baud;
  uint32_t serialConfig;
  int rxPin;
  int txPin;
  bool fourArgBegin;

  HardwareSerial()
      : begun(false),
        baud(0),
        serialConfig(0),
        rxPin(-1),
        txPin(-1),
        fourArgBegin(false) {}

  virtual ~HardwareSerial() {}

  virtual void begin(unsigned long speed) {
    begun = true;
    baud = speed;
    fourArgBegin = false;
  }

  virtual void begin(unsigned long speed, uint32_t config, int rx, int tx) {
    begun = true;
    baud = speed;
    serialConfig = config;
    rxPin = rx;
    txPin = tx;
    fourArgBegin = true;
  }

  int available() override { return 0; }
  int read() override { return -1; }
  size_t write(uint8_t) override { return 1; }
};
