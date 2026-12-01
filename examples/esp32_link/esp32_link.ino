// ESP32 side of the rover link.
//
// Wiring to the Mega 2560 (cross TX and RX, share ground):
//   Mega pin 18 TX1 -- 1k --+-- ESP32 GPIO26 RX
//                           |
//                          2k
//                           |
//                          GND
//   Mega pin 19 RX1 <--------- ESP32 GPIO27 TX (3.3 V, direct)
//   Mega GND ----------------- ESP32 GND
//
// Mega TX is 5 V. GPIO26 is not 5 V tolerant, so the 1k/2k divider drops
// that wire to about 3.3 V. GPIO6-11 are the flash chip: begin() rejects
// them. GPIO34-39 can be RX but cannot be TX.
//
// Defaults are RX GPIO26, TX GPIO27, 250000 baud. Both boards must use
// the same speed. Older rover firmware used 115200:
//   RoverLinkConfig cfg;
//   cfg.baud = 115200;
//   cfg.rxPin = 16;   // optional
//   cfg.txPin = 17;
//   rover.begin(cfg);

#include <Arduino.h>
#include <RoverLink.h>

static const uint8_t kDemoType = 0xF3;  // test message, not a motor command
static const uint32_t kSendPeriodMs = 500;

// Named rover, not link: the ESP32 core already has a function called link().
static RoverLink rover(Serial1);

static uint32_t g_lastSendMs = 0;
static uint32_t g_lastIdleMs = 0;
static uint32_t g_lastRxMs = 0;
static uint16_t g_counter = 0;

static void peerConfirmed() {
  Serial.println(F("Other board confirmed the last message"));
}

static void printFrame(const RoverFrame& frame) {
  Serial.print(F("RX type 0x"));
  Serial.print(frame.type, HEX);
  Serial.print(F(" ack "));
  Serial.print(frame.ack);
  Serial.print(F(" id "));
  Serial.print(frame.id);
  Serial.print(F(" length "));
  Serial.print(frame.length);
  Serial.print(F(" data"));
  for (uint8_t i = 0; i < frame.length; i++) {
    Serial.print(" ");
    Serial.print(frame.data[i], HEX);
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  if (!rover.begin()) {
    Serial.println(F("ESP32 pins rejected. GPIO6-11 are flash. GPIO34-39 cannot transmit."));
    return;
  }
  rover.onAck(peerConfirmed);
  g_lastSendMs = millis();
  g_lastIdleMs = g_lastSendMs;
  Serial.print(F("ESP32 link ready. RX GPIO"));
  Serial.print(rover.config().rxPin);
  Serial.print(F(" TX GPIO"));
  Serial.print(rover.config().txPin);
  Serial.print(F(" at "));
  Serial.println(rover.config().baud);
}

void loop() {
  const RoverLinkError err = rover.update();

  RoverFrame frame;
  if (rover.read(frame)) {
    g_lastRxMs = millis();
    printFrame(frame);
  }

  if (err == ROVER_ERR_CRC) {
    Serial.println(F("Dropped a frame, CRC did not match"));
  } else if (err == ROVER_ERR_GAP) {
    Serial.println(F("Dropped a frame, gap between bytes"));
  } else if (err == ROVER_ERR_LENGTH) {
    Serial.println(F("Dropped a frame, length was over 6"));
  } else if (err == ROVER_ERR_NO_ACK) {
    Serial.println(F("No ack after retries"));
  }

  const uint32_t nowMs = millis();
  if (static_cast<uint32_t>(nowMs - g_lastSendMs) >= kSendPeriodMs) {
    g_lastSendMs = nowMs;
    // Low byte first. Both the Mega and the ESP32 store numbers that way.
    const uint8_t payload[2] = {static_cast<uint8_t>(g_counter),
                                static_cast<uint8_t>(g_counter >> 8)};
    g_counter++;
    if (!rover.send(kDemoType, payload, 2, ROVER_ACK_REQUEST)) {
      Serial.println(F("Could not queue the message"));
    }
  }

  if (g_lastRxMs == 0 && static_cast<uint32_t>(nowMs - g_lastIdleMs) >= 2000) {
    g_lastIdleMs = nowMs;
    Serial.println(F("Waiting for a frame on Serial1"));
  }
}
