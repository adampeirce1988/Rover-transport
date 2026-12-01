// ESP32 side of the rover link.
//
// Serial1 defaults to GPIO26 RX and GPIO27 TX (ROVER_TRANSPORT_RX_PIN /
// ROVER_TRANSPORT_TX_PIN). Override with those build flags, or call
// rover_transport_begin(Serial1, baud, rx, tx). GPIO6-11 are rejected.
// There is no pin override on the Mega; Serial1 is TX1=18, RX1=19.
//
// Wiring to the Mega 2560 (cross TX and RX, share ground):
//   Mega TX1 pin 18 -- resistor divider --> ESP32 GPIO26 (RX)
//   Mega RX1 pin 19 <------------------- ESP32 GPIO27 (TX, 3.3 V, direct)
//   Mega GND        --------------------- ESP32 GND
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
  if (!rover_transport_begin(Serial1, kLinkBaud)) {
    Serial.println("ESP32 link pins rejected");
    return;
  }
  Serial.print("ESP32 link on Serial1 RX ");
  Serial.print(ROVER_TRANSPORT_RX_PIN);
  Serial.print(" TX ");
  Serial.print(ROVER_TRANSPORT_TX_PIN);
  Serial.println(" at 115200");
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
