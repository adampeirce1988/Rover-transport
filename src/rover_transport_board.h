#ifndef ROVER_TRANSPORT_BOARD_H
#define ROVER_TRANSPORT_BOARD_H

#include <stdint.h>

namespace rover {

enum BoardKind {
  BOARD_UNKNOWN = 0,
  BOARD_ESP32 = 1,
  BOARD_MEGA2560 = 2
};

// Software-UART loopback depth from global_config.h.
// ESP32: MAX_SERIAL_BUFFER_SIZE 128. Mega branch: 64.
// The hardware UART uses the core's own buffer; these sizes only affect
// TimedLoopback, which is the on-board self-test path.

#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
static const BoardKind BOARD = BOARD_ESP32;
static const uint16_t LOOPBACK_CAPACITY = 128;
#elif defined(__AVR_ATmega2560__)
static const BoardKind BOARD = BOARD_MEGA2560;
static const uint16_t LOOPBACK_CAPACITY = 64;
#else
static const BoardKind BOARD = BOARD_UNKNOWN;
static const uint16_t LOOPBACK_CAPACITY = 64;
#endif

}  // namespace rover

#endif
