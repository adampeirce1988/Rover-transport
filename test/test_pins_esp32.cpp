// Compiled with -DESP32. begin() must reject flash pins and input-only TX,
// and must not call HardwareSerial::begin when it rejects them.

#include <stdio.h>

#include "RoverLink.h"

uint32_t g_test_micros = 0;

static int fail(const char* message) {
  printf("FAIL %s\n", message);
  return 1;
}

int main() {
  HardwareSerial rejected;
  RoverLink bad(rejected);
  RoverLinkConfig cfg;
  cfg.rxPin = 9;
  cfg.txPin = 10;
  if (bad.begin(cfg)) {
    return fail("GPIO9/GPIO10 were accepted");
  }
  if (rejected.begun) {
    return fail("UART was started on rejected pins");
  }

  for (int pin = 6; pin <= 11; pin++) {
    RoverLinkConfig asRx = cfg;
    asRx.rxPin = pin;
    asRx.txPin = 27;
    HardwareSerial serial;
    RoverLink link(serial);
    if (link.begin(asRx) || serial.begun) {
      return fail("a flash pin was accepted as RX");
    }
    RoverLinkConfig asTx = cfg;
    asTx.rxPin = 26;
    asTx.txPin = pin;
    HardwareSerial serialTx;
    RoverLink linkTx(serialTx);
    if (linkTx.begin(asTx) || serialTx.begun) {
      return fail("a flash pin was accepted as TX");
    }
  }

  for (int pin = 34; pin <= 39; pin++) {
    RoverLinkConfig asTx;
    asTx.rxPin = 26;
    asTx.txPin = pin;
    HardwareSerial serial;
    RoverLink link(serial);
    if (link.begin(asTx) || serial.begun) {
      return fail("an input-only pin was accepted as TX");
    }
    if (link.setPins(26, pin)) {
      return fail("setPins accepted an input-only TX");
    }
  }

  HardwareSerial ok;
  RoverLink link(ok);
  if (!link.begin()) {
    return fail("default pins were rejected");
  }
  if (!ok.fourArgBegin || ok.rxPin != 26 || ok.txPin != 27 || ok.baud != 250000) {
    return fail("default begin did not open GPIO26/GPIO27 at 250000");
  }
  if (ok.serialConfig != SERIAL_8N1) {
    return fail("UART was not opened 8N1");
  }

  if (!link.setPins(16, 17) || ok.rxPin != 16 || ok.txPin != 17) {
    return fail("setPins did not move a running UART");
  }
  if (link.setPins(26, 34) || ok.txPin != 17) {
    return fail("rejected setPins changed the running UART");
  }

  RoverLinkConfig inputOnlyRx;
  inputOnlyRx.rxPin = 34;
  inputOnlyRx.txPin = 27;
  inputOnlyRx.baud = 115200;
  if (!link.begin(inputOnlyRx) || ok.rxPin != 34 || ok.txPin != 27 || ok.baud != 115200) {
    return fail("GPIO34 was rejected as RX");
  }

  RoverLinkConfig inputOnlyRx39;
  inputOnlyRx39.rxPin = 39;
  inputOnlyRx39.txPin = 26;
  HardwareSerial rx39;
  RoverLink link39(rx39);
  if (!link39.begin(inputOnlyRx39) || rx39.rxPin != 39 || rx39.txPin != 26) {
    return fail("GPIO39 was rejected as RX");
  }

  RoverFifo fifo;
  if (fifo.capacity() != 128) {
    return fail("ESP32 fifo default is not 128");
  }
  RoverLink looped(fifo);
  RoverLinkConfig badPins;
  badPins.rxPin = 9;
  badPins.txPin = 10;
  if (!looped.begin(badPins) || fifo.byteTimeUs() != 40) {
    return fail("fifo begin did not ignore pins and use 250000 baud");
  }

  printf("ESP32 pin checks passed\n");
  return 0;
}
