#ifndef ROVER_TRANSPORT_CODEC_H
#define ROVER_TRANSPORT_CODEC_H

#include <stdint.h>

#include "rover_transport_types.h"

namespace rover {

enum DecodeStatus {
  DECODE_OK = 0,
  DECODE_TOO_SHORT,
  DECODE_BAD_START,
  DECODE_BAD_DLC,
  DECODE_BAD_LENGTH,
  DECODE_BAD_CRC
};

// CRC-8, polynomial 0x07, initial value 0, no reflection, xor-out 0.
// Same byte-at-a-time routine as transport_internal.cpp.
uint8_t crc8Update(uint8_t crc, uint8_t byte);

// CRC over TYPE, ACK, ID, DLC, and the first DLC payload bytes.
// Returns 0 when DLC is above MAX_PAYLOAD_LEN.
uint8_t crc8OfFrame(const Frame& frame);

// START | TYPE | ACK | ID | DLC | payload[0..DLC) | CRC.
// CRC is computed here. The Frame::CRC field is not trusted.
// Returns false when DLC is above MAX_PAYLOAD_LEN.
bool encodeFrame(const Frame& frame, WireBuffer& out);

// One-shot check of a buffer already framed as above.
DecodeStatus decodeFrame(const uint8_t* bytes, uint8_t length, Frame& out);

}  // namespace rover

#endif
