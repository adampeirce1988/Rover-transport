// Mega 2560 side of the rover link.
//
// Wiring to the ESP32 (cross TX and RX, share ground):
//   Mega TX1 pin 18 -- resistor divider --> ESP32 GPIO26 (RX)
//   Mega RX1 pin 19 <------------------- ESP32 GPIO27 (TX, 3.3 V, direct)
//   Mega GND        --------------------- ESP32 GND
//
// Mega TX1 is 5 V. GPIO26 is not 5 V tolerant, so that direction uses a
// resistor divider. Mega RX1 reading the ESP32's 3.3 V TX is generally fine.
// Serial1 pins on this board are fixed. There is no RX/TX override here.
//
// Debug stays on Serial (pins 0/1). The controller plotter uses 250000 there.
// The link stays on Serial1 at 115200, which is COMS_PORT in tracked_rover
// and com_port_baud_rate in the controller.
//
// The sketch sends test type 0xF3 (MSG_TEST_VALID in the rover protocol map)
// so a board that still runs the old dispatcher will not treat it as a
// motor command or an emergency stop.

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
  Serial1.begin(kLinkBaud);
  g_last_send_ms = millis();
  g_last_idle_ms = g_last_send_ms;
  Serial.println("Mega 2560 link ready on Serial1 (TX1=18, RX1=19) at 115200");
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
    // Little-endian uint16. Both the Mega and the ESP32 store integers that way.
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
