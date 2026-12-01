#ifndef ROVER_TRANSPORT_PINS_H
#define ROVER_TRANSPORT_PINS_H

#include <stdint.h>

// ESP32 UART1 pins for the inter-board link.
//
// GPIO26 RX and GPIO27 TX are the configured defaults. Override them before
// this header is included, or with build flags:
//   -DROVER_TRANSPORT_RX_PIN=16 -DROVER_TRANSPORT_TX_PIN=17
// or pass pins to rover_transport_begin() on ESP32.
//
// GPIO6-11 are the ESP32 flash pins and are rejected. The Mega 2560 link is
// Serial1 on fixed pads (TX1 = 18, RX1 = 19). Pin overrides are not offered
// on that board.

#ifndef ROVER_TRANSPORT_RX_PIN
#define ROVER_TRANSPORT_RX_PIN 26
#endif

#ifndef ROVER_TRANSPORT_TX_PIN
#define ROVER_TRANSPORT_TX_PIN 27
#endif

namespace rover {

// True when a pin can be an ESP32 UART pad. Flash strap GPIO6-11 is refused.
constexpr bool esp32PinAllowed(int pin) {
  return pin >= 0 && !(pin >= 6 && pin <= 11);
}

constexpr bool esp32LinkPinsAllowed(int rx_pin, int tx_pin) {
  return esp32PinAllowed(rx_pin) && esp32PinAllowed(tx_pin);
}

}  // namespace rover

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
static_assert(rover::esp32LinkPinsAllowed(ROVER_TRANSPORT_RX_PIN, ROVER_TRANSPORT_TX_PIN),
              "ROVER_TRANSPORT_RX_PIN / ROVER_TRANSPORT_TX_PIN must be set and outside GPIO6-11");
#endif

#if defined(ARDUINO) && (defined(ESP32) || defined(ARDUINO_ARCH_ESP32))
#include <Arduino.h>

// Opens UART1 on the given pads. Defaults are ROVER_TRANSPORT_RX_PIN and
// ROVER_TRANSPORT_TX_PIN. Returns false, and does not call begin(), when a
// pin is negative or in GPIO6-11. Not declared on the Mega.
inline bool rover_transport_begin(HardwareSerial& port, uint32_t baud, int rx_pin, int tx_pin) {
  if (!rover::esp32LinkPinsAllowed(rx_pin, tx_pin)) {
    return false;
  }
  port.begin(baud, SERIAL_8N1, rx_pin, tx_pin);
  return true;
}

inline bool rover_transport_begin(HardwareSerial& port, uint32_t baud) {
  return rover_transport_begin(port, baud, ROVER_TRANSPORT_RX_PIN, ROVER_TRANSPORT_TX_PIN);
}
#endif

#endif
