#ifndef ROVER_TRANSPORT_TYPES_H
#define ROVER_TRANSPORT_TYPES_H

#include <stddef.h>
#include <stdint.h>

#include "rover_transport_config.h"

namespace rover {

// Compared directly with the uint8_t ACK field. Values are the wire values.
namespace TRANSPORT_ACK_TYPE {
static const uint8_t NORMAL_FRAME = 0x00;
static const uint8_t ACK_REQUEST = 0x01;
static const uint8_t ACK_RESPONSE = 0x02;
static const uint8_t NACK = 0x03;
}  // namespace TRANSPORT_ACK_TYPE

// Numeric order matches tracked_rover so a log that stores the raw value
// stays comparable. A few enumerators are never produced; they exist so the
// existing logger switches still compile.
enum class RX_RETURN_CODES : uint8_t {
  WAITING_FOR_START = 0,
  START_RECEIVED,
  TYPE_RECEIVED,
  ACK_REQUEST_RECEIVED,
  ACK_RESPONSE_RECEIVED,
  NACK_REQUEST_RECEIVED,
  NORMAL_FRAME_RECEIVED,
  ACK_RESPONSE_SENT,
  ID_RECEIVED,
  DLC_RECEIVED,
  RECEIVING_DATA,
  PAYLOAD_COMPLETE,
  ACK_READY,
  INVALID_TYPE,
  ACK_OUT_OF_RANGE,
  DLC_OVER_CAPACITY,
  PAYLOAD_OVERFLOW,
  CRC_ERROR,
  MSG_TIMEOUT_ERROR,
  FRAME_READY,
  UNINITIALIZED
};

enum class TX_RETURN_CODES : uint8_t {
  UNINITIALIZED = 0,
  TX_IDLE_STATE,
  TX_PENDING_ACK,
  RESENDING_MSG,
  TX_TRANSMISSION_SUCCESS,
  TX_ACK_TRANSMISSION_SUCCESS,
  TX_RETRY_TRANSMISSION_SUCCESS,
  TX_TRANSMISSION_ERROR,
  ACK_NOT_RECEIVED,
  ACK_MISMATCHED,
  ACK_WDT_TIMEOUT,
  TX_BUFFER_OVERFLOW
};

enum class TX_FAULT_MODE : uint8_t {
  NONE = 0,
  TYPE_CHANGE,
  ACK_CHANGE,
  ID_CHANGE,
  RAND_DLC_CHANGE,
  DLC_OVER_MAX_CAPACITY,
  CRC_RAND_FLIP_BIT,
  CRC_CHANGE,
  RAND_DATA_FLIP_BIT,
  RAND_DATA_CHANGE
};

// In-memory frame. Every field is one byte, so the layout has no padding on
// AVR or Xtensa. The link never memcpy's this struct onto the UART; it writes
// each field. Multi-byte payload values are the protocol layer's job.
struct Frame {
  uint8_t TYPE;
  uint8_t ACK;
  uint8_t ID;
  uint8_t DLC;
  uint8_t payload[MAX_PAYLOAD_LEN];
  uint8_t CRC;
};

static const uint8_t WIRE_HEADER_LEN = 4;  // TYPE ACK ID DLC
static const uint8_t WIRE_OVERHEAD = 6;    // START + header + CRC
static const uint8_t WIRE_MAX_LEN = WIRE_OVERHEAD + MAX_PAYLOAD_LEN;

struct WireBuffer {
  uint8_t bytes[WIRE_MAX_LEN];
  uint8_t length;
};

inline void clearFrame(Frame& frame) {
  frame.TYPE = 0;
  frame.ACK = 0;
  frame.ID = 0;
  frame.DLC = 0;
  for (uint8_t i = 0; i < MAX_PAYLOAD_LEN; i++) {
    frame.payload[i] = 0;
  }
  frame.CRC = 0;
}

}  // namespace rover

static_assert(sizeof(uint8_t) == 1, "uint8_t must be one byte");
static_assert(sizeof(uint16_t) == 2, "uint16_t must be two bytes");
static_assert(sizeof(uint32_t) == 4, "uint32_t must be four bytes");
static_assert(sizeof(rover::Frame) == 11, "Frame gained padding; keep it byte-packed");
static_assert(offsetof(rover::Frame, CRC) == 10, "Frame field order changed");

#endif
