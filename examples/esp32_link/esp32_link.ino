// ESP32 side of the rover link.
//
// tracked_rover opens the link with Serial1.begin(baud) and no pin arguments.
// On ESP32 that is UART1, and the pins come from the Arduino core, not from
// this sketch. Core 4.0.0 (PlatformIO espressif32 9.0.0) defaults UART1 to
// GPIO26 RX and GPIO27 TX, and calls those defaults arbitrary. Older 2.x
// cores used GPIO9/GPIO10, which are flash pins on WROOM modules.
// Pass -DROVER_LINK_RX_PIN and -DROVER_LINK_TX_PIN to choose the wired pins.
//
// Wiring to the Mega 2560 (cross TX and RX, share ground):
//   ESP32 Serial1 TX  ->  Mega RX1 pin 19, through a level shifter
//   ESP32 Serial1 RX  <-  Mega TX1 pin 18, through a divider or shifter
//   ESP32 GND         --  Mega GND
//
// Mega TX is 5 V. Do not land it on an ESP32 pin directly.
//
// USB Serial is the debug console. Serial1 is the inter-board link, matching
// COMS_PORT in tracked_rover. Demo type 0xF3 is MSG_TEST_VALID.

#include <Arduino.h>
#include <rover_transport.h>

static const uint32_t kDebugBaud = 115200;
static const uint32_t kLinkBaud = 115200;
static const uint8_t kDemoType = 0xF3;
static const uint32_t kSendPeriodMs = 500;
static const uint32_t kIdleReportMs = 2000;

#ifndef ROVER_LINK_RX_PIN
#define ROVER_LINK_RX_PIN -1
#endif
#ifndef ROVER_LINK_TX_PIN
#define ROVER_LINK_TX_PIN -1
#endif

static uint32_t linkMicros() { return static_cast<uint32_t>(micros()); }

static rover::ArduinoStreamPort g_port(Serial1);
static rover::TransportLink g_link(g_port, linkMicros);

static uint32_t g_last_send_ms = 0;
static uint32_t g_last_idle_ms = 0;
static uint32_t g_last_rx_ms = 0;
static uint16_t g_counter = 0;

static void printFrame(const rover::Frame& frame) {
  Serial.print("RX type 0x");
  Serial.print(frame.TYPE, HEX);
  Serial.print(" ack ");
  Serial.print(frame.ACK);
  Serial.print(" id ");
  Serial.print(frame.ID);
  Serial.print(" dlc ");
  Serial.print(frame.DLC);
  Serial.print(" data");
  for (uint8_t i = 0; i < frame.DLC; i++) {
    Serial.print(" ");
    Serial.print(frame.payload[i], HEX);
  }
  Serial.print(" crc 0x");
  Serial.println(frame.CRC, HEX);
}

void setup() {
  Serial.begin(kDebugBaud);
#if ROVER_LINK_RX_PIN >= 0 && ROVER_LINK_TX_PIN >= 0
  Serial1.begin(kLinkBaud, SERIAL_8N1, ROVER_LINK_RX_PIN, ROVER_LINK_TX_PIN);
  Serial.print("ESP32 link on Serial1 pins RX ");
  Serial.print(ROVER_LINK_RX_PIN);
  Serial.print(" TX ");
  Serial.println(ROVER_LINK_TX_PIN);
#else
  Serial1.begin(kLinkBaud);
  Serial.println("ESP32 link on Serial1 default UART1 pins at 115200");
#endif
  g_last_send_ms = millis();
  g_last_idle_ms = g_last_send_ms;
}

void loop() {
  const rover::RX_RETURN_CODES rx = g_link.updateRx();
  g_link.updateTx();

  rover::Frame frame;
  if (g_link.getFrame(frame)) {
    g_last_rx_ms = millis();
    printFrame(frame);
  } else if (rx == rover::RX_RETURN_CODES::CRC_ERROR) {
    Serial.println("RX CRC mismatch");
  } else if (rx == rover::RX_RETURN_CODES::MSG_TIMEOUT_ERROR) {
    Serial.println("RX byte timeout");
  } else if (rx == rover::RX_RETURN_CODES::DLC_OVER_CAPACITY) {
    Serial.println("RX DLC above 6");
  }

  const uint32_t now_ms = millis();
  if (static_cast<uint32_t>(now_ms - g_last_send_ms) >= kSendPeriodMs) {
    g_last_send_ms = now_ms;
    const uint8_t payload[2] = {static_cast<uint8_t>(g_counter),
                                static_cast<uint8_t>(g_counter >> 8)};
    g_counter++;
    if (!g_link.queueMessage(kDemoType, rover::TRANSPORT_ACK_TYPE::ACK_REQUEST, 2, payload)) {
      Serial.println("TX queue rejected");
    }
  }

  if (g_last_rx_ms == 0 && static_cast<uint32_t>(now_ms - g_last_idle_ms) >= kIdleReportMs) {
    g_last_idle_ms = now_ms;
    Serial.println("Waiting for a frame on Serial1");
  }
}
