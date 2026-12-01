#ifndef ROVER_TRANSPORT_CONFIG_H
#define ROVER_TRANSPORT_CONFIG_H

#include <stdint.h>

// Wire-format and timing constants taken from tracked_rover
// lib/config/global_config.h and lib/transport_layer. Both boards use the
// same values. Buffer capacities differ and are selected in
// rover_transport_board.h because they belong to the software loopback,
// not to the bytes on the wire.

namespace rover {

static const uint8_t START_BYTE = 0xFF;

// TYPE + ACK + ID + DLC + payload[DLC] + CRC. START_BYTE is not covered.
static const uint8_t MAX_PAYLOAD_LEN = 6;

// Receiver aborts a partial frame when this much time passes between bytes.
static const uint32_t MSG_WDT_TIMEOUT_US = 35000UL;

// Transmitter waits this long for an ACK before resending.
static const uint32_t ACK_WDT_TIMEOUT_US = 65000UL;

// Resends after the original transmission. Four frames total, then failure.
static const uint8_t TX_MAX_RETRIES = 3;

// 8N1 bit time used by the software loopback.
// tracked_rover adds 0.5f after an integer division, which does not change
// the result. 115200 baud -> 86 us per byte.
static const uint8_t LOOPBACK_BITS_PER_BYTE = 10;

static const uint32_t LINK_BAUD = 115200UL;

#if defined(ESP8266) || defined(ARDUINO_ARCH_ESP8266)
#warning "RoverTransport is for the ESP32 and the Mega 2560. The rover sources do not target ESP8266."
#endif

}  // namespace rover

#endif
