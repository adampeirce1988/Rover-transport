#include "rover_transport_codec.h"

namespace rover {

uint8_t crc8Update(uint8_t crc, uint8_t byte) {
  crc = static_cast<uint8_t>(crc ^ byte);
  for (uint8_t i = 0; i < 8; i++) {
    if ((crc & 0x80) != 0) {
      crc = static_cast<uint8_t>((crc << 1) ^ 0x07);
    } else {
      crc = static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

uint8_t crc8OfFrame(const Frame& frame) {
  if (frame.DLC > MAX_PAYLOAD_LEN) {
    return 0;
  }
  uint8_t crc = 0;
  crc = crc8Update(crc, frame.TYPE);
  crc = crc8Update(crc, frame.ACK);
  crc = crc8Update(crc, frame.ID);
  crc = crc8Update(crc, frame.DLC);
  for (uint8_t i = 0; i < frame.DLC; i++) {
    crc = crc8Update(crc, frame.payload[i]);
  }
  return crc;
}

bool encodeFrame(const Frame& frame, WireBuffer& out) {
  if (frame.DLC > MAX_PAYLOAD_LEN) {
    out.length = 0;
    return false;
  }
  uint8_t index = 0;
  out.bytes[index++] = START_BYTE;
  out.bytes[index++] = frame.TYPE;
  out.bytes[index++] = frame.ACK;
  out.bytes[index++] = frame.ID;
  out.bytes[index++] = frame.DLC;
  for (uint8_t i = 0; i < frame.DLC; i++) {
    out.bytes[index++] = frame.payload[i];
  }
  Frame covered = frame;
  out.bytes[index++] = crc8OfFrame(covered);
  out.length = index;
  return true;
}

DecodeStatus decodeFrame(const uint8_t* bytes, uint8_t length, Frame& out) {
  clearFrame(out);
  if (bytes == 0 || length < WIRE_OVERHEAD) {
    return DECODE_TOO_SHORT;
  }
  if (bytes[0] != START_BYTE) {
    return DECODE_BAD_START;
  }
  const uint8_t dlc = bytes[4];
  if (dlc > MAX_PAYLOAD_LEN) {
    return DECODE_BAD_DLC;
  }
  const uint8_t expected = static_cast<uint8_t>(WIRE_OVERHEAD + dlc);
  if (length != expected) {
    return DECODE_BAD_LENGTH;
  }

  out.TYPE = bytes[1];
  out.ACK = bytes[2];
  out.ID = bytes[3];
  out.DLC = dlc;
  for (uint8_t i = 0; i < dlc; i++) {
    out.payload[i] = bytes[5 + i];
  }
  out.CRC = bytes[5 + dlc];
  if (out.CRC != crc8OfFrame(out)) {
    return DECODE_BAD_CRC;
  }
  return DECODE_OK;
}

}  // namespace rover
