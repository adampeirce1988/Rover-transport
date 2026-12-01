#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <deque>
#include <vector>

#include "rover_transport.h"

namespace {

int g_failures = 0;
uint32_t g_now_us = 0;
int g_ack_callbacks = 0;

uint32_t testMicros() { return g_now_us; }

void onAck() { g_ack_callbacks++; }

#define EXPECT(cond)                                                       \
  do {                                                                     \
    if (!(cond)) {                                                         \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);              \
      g_failures++;                                                        \
    }                                                                      \
  } while (0)

class MemoryPort : public rover::IBytePort {
 public:
  std::vector<uint8_t> written;
  std::deque<uint8_t> incoming;

  void writeByte(uint8_t byte) { written.push_back(byte); }

  int available() { return static_cast<int>(incoming.size()); }

  int readByte() {
    if (incoming.empty()) {
      return -1;
    }
    const uint8_t byte = incoming.front();
    incoming.pop_front();
    return byte;
  }

  void push(const uint8_t* bytes, uint8_t length) {
    for (uint8_t i = 0; i < length; i++) {
      incoming.push_back(bytes[i]);
    }
  }
};

class CrossPort : public rover::IBytePort {
 public:
  std::deque<uint8_t>* tx;
  std::deque<uint8_t>* rx;

  CrossPort(std::deque<uint8_t>* tx_queue, std::deque<uint8_t>* rx_queue)
      : tx(tx_queue), rx(rx_queue) {}

  void writeByte(uint8_t byte) { tx->push_back(byte); }

  int available() { return static_cast<int>(rx->size()); }

  int readByte() {
    if (rx->empty()) {
      return -1;
    }
    const uint8_t byte = rx->front();
    rx->pop_front();
    return byte;
  }
};

rover::Frame makeFrame(uint8_t type, uint8_t ack, uint8_t id, const uint8_t* payload,
                       uint8_t dlc) {
  rover::Frame frame;
  rover::clearFrame(frame);
  frame.TYPE = type;
  frame.ACK = ack;
  frame.ID = id;
  frame.DLC = dlc;
  for (uint8_t i = 0; i < dlc; i++) {
    frame.payload[i] = payload[i];
  }
  return frame;
}

void expectWire(const rover::Frame& frame, const uint8_t* expected, uint8_t length) {
  rover::WireBuffer wire;
  EXPECT(rover::encodeFrame(frame, wire));
  EXPECT(wire.length == length);
  if (wire.length == length) {
    EXPECT(memcmp(wire.bytes, expected, length) == 0);
  }
  rover::Frame decoded;
  EXPECT(rover::decodeFrame(wire.bytes, wire.length, decoded) == rover::DECODE_OK);
  EXPECT(decoded.TYPE == frame.TYPE);
  EXPECT(decoded.ACK == frame.ACK);
  EXPECT(decoded.ID == frame.ID);
  EXPECT(decoded.DLC == frame.DLC);
  EXPECT(decoded.CRC == wire.bytes[wire.length - 1]);
}

// Reference frames from the serial-monitor log committed as the file `test`
// (not a test/ directory) at the root of adampeirce1988/tracked_rover.
// Branch main, commit 99be3349e7c7fb0b4143e90a674359c7a82ec080
// (2026-08-17, same SHA as built-in-trasmission-self-test). Lines 1-5.
// The log prints hex without leading zeros, so "1" is 0x01 and "0" is 0x00.
// esp32-ota (0cf7f139) does not contain this file.
void testKnownVectors() {
  const uint8_t ack_req[] = {0xFF, 0x01, 0x01, 0x01, 0x00, 0x68};
  const uint8_t ack_rsp[] = {0xFF, 0x01, 0x02, 0x01, 0x00, 0xD5};
  const uint8_t logged_a[] = {0xFF, 0x8C, 0x01, 0x04, 0x01, 0x22, 0x47};
  const uint8_t logged_b[] = {0xFF, 0xBC, 0x00, 0x03, 0x01, 0x45, 0x23};

  expectWire(makeFrame(0x01, 0x01, 0x01, 0, 0), ack_req, sizeof(ack_req));
  expectWire(makeFrame(0x01, 0x02, 0x01, 0, 0), ack_rsp, sizeof(ack_rsp));
  const uint8_t payload_a[] = {0x22};
  const uint8_t payload_b[] = {0x45};
  expectWire(makeFrame(0x8C, 0x01, 0x04, payload_a, 1), logged_a, sizeof(logged_a));
  expectWire(makeFrame(0xBC, 0x00, 0x03, payload_b, 1), logged_b, sizeof(logged_b));

  rover::Frame empty = makeFrame(0, 0, 0, 0, 0);
  EXPECT(rover::crc8OfFrame(empty) == 0x00);

  rover::Frame too_big = empty;
  too_big.DLC = 7;
  rover::WireBuffer rejected;
  EXPECT(!rover::encodeFrame(too_big, rejected));

  uint8_t bad[sizeof(ack_req)];
  memcpy(bad, ack_req, sizeof(bad));
  bad[5] ^= 0x01;
  rover::Frame decoded;
  EXPECT(rover::decodeFrame(bad, sizeof(bad), decoded) == rover::DECODE_BAD_CRC);
  bad[0] = 0x00;
  EXPECT(rover::decodeFrame(bad, sizeof(bad), decoded) == rover::DECODE_BAD_START);

  const uint8_t oversize[] = {0xFF, 0x01, 0x00, 0x01, 0x07, 0x00};
  EXPECT(rover::decodeFrame(oversize, sizeof(oversize), decoded) == rover::DECODE_BAD_DLC);
}

void testStreamingLogFrame() {
  MemoryPort port;
  rover::TransportLink link(port, testMicros);
  const uint8_t logged[] = {0xFF, 0xBC, 0x00, 0x03, 0x01, 0x45, 0x23};
  port.push(logged, sizeof(logged));

  rover::RX_RETURN_CODES last = rover::RX_RETURN_CODES::UNINITIALIZED;
  for (uint8_t i = 0; i < sizeof(logged); i++) {
    last = link.updateRx();
  }
  EXPECT(last == rover::RX_RETURN_CODES::FRAME_READY);
  EXPECT(link.frameAvailable());
  rover::Frame frame;
  EXPECT(link.getFrame(frame));
  EXPECT(!link.frameAvailable());
  EXPECT(frame.TYPE == 0xBC);
  EXPECT(frame.ACK == rover::TRANSPORT_ACK_TYPE::NORMAL_FRAME);
  EXPECT(frame.ID == 0x03);
  EXPECT(frame.DLC == 1);
  EXPECT(frame.payload[0] == 0x45);
  EXPECT(frame.CRC == 0x23);
  EXPECT(!link.getFrame(frame));
}

void testAckRequestAutoResponse() {
  MemoryPort port;
  rover::TransportLink link(port, testMicros);
  const uint8_t request[] = {0xFF, 0x01, 0x01, 0x01, 0x00, 0x68};
  port.push(request, sizeof(request));
  for (uint8_t i = 0; i < sizeof(request); i++) {
    link.updateRx();
  }
  EXPECT(link.frameAvailable());
  rover::Frame frame;
  EXPECT(link.getFrame(frame));
  EXPECT(frame.ACK == rover::TRANSPORT_ACK_TYPE::ACK_REQUEST);

  const rover::TX_RETURN_CODES tx = link.updateTx();
  EXPECT(tx == rover::TX_RETURN_CODES::TX_ACK_TRANSMISSION_SUCCESS);
  const uint8_t response[] = {0xFF, 0x01, 0x02, 0x01, 0x00, 0xD5};
  EXPECT(port.written.size() == sizeof(response));
  EXPECT(memcmp(port.written.data(), response, sizeof(response)) == 0);

  // The ACK response itself is not a second application frame.
  port.written.clear();
  port.push(response, sizeof(response));
  rover::RX_RETURN_CODES last = rover::RX_RETURN_CODES::UNINITIALIZED;
  for (uint8_t i = 0; i < sizeof(response); i++) {
    last = link.updateRx();
  }
  EXPECT(last == rover::RX_RETURN_CODES::ACK_READY);
  EXPECT(!link.frameAvailable());
}

void testPayloadCanContainStartByte() {
  MemoryPort port;
  rover::TransportLink link(port, testMicros);
  const uint8_t payload[] = {0xFF, 0x00, 0xFF};
  rover::Frame frame = makeFrame(0x11, rover::TRANSPORT_ACK_TYPE::NORMAL_FRAME, 0x02, payload, 3);
  rover::WireBuffer wire;
  EXPECT(rover::encodeFrame(frame, wire));
  port.push(wire.bytes, wire.length);

  rover::RX_RETURN_CODES last = rover::RX_RETURN_CODES::UNINITIALIZED;
  for (uint8_t i = 0; i < wire.length; i++) {
    last = link.updateRx();
  }
  EXPECT(last == rover::RX_RETURN_CODES::FRAME_READY);
  rover::Frame out;
  EXPECT(link.getFrame(out));
  EXPECT(out.DLC == 3);
  EXPECT(out.payload[0] == 0xFF);
  EXPECT(out.payload[2] == 0xFF);
  EXPECT(!link.frameAvailable());
  EXPECT(link.updateRx() == rover::RX_RETURN_CODES::UNINITIALIZED);
}

void testRejectsAndResyncs() {
  MemoryPort port;
  rover::TransportLink link(port, testMicros);

  const uint8_t payload[] = {0x10};
  rover::Frame good = makeFrame(0x11, rover::TRANSPORT_ACK_TYPE::NORMAL_FRAME, 0x04, payload, 1);
  rover::WireBuffer wire;
  EXPECT(rover::encodeFrame(good, wire));

  const uint8_t junk[] = {0x00, 0x11, 0x22};
  port.push(junk, sizeof(junk));
  // ACK 0x04 is not a defined ack value.
  const uint8_t bad_ack[] = {0xFF, 0x01, 0x04};
  port.push(bad_ack, sizeof(bad_ack));
  port.push(wire.bytes, wire.length);

  bool saw_bad_ack = false;
  bool saw_frame = false;
  rover::Frame out;
  for (int i = 0; i < 20; i++) {
    const rover::RX_RETURN_CODES status = link.updateRx();
    if (status == rover::RX_RETURN_CODES::ACK_OUT_OF_RANGE) {
      saw_bad_ack = true;
    }
    if (link.getFrame(out)) {
      saw_frame = true;
    }
  }
  EXPECT(saw_bad_ack);
  EXPECT(saw_frame);
  EXPECT(out.TYPE == 0x11);
  EXPECT(out.payload[0] == 0x10);

  const uint8_t oversize[] = {0xFF, 0x01, 0x00, 0x01, 0x07};
  port.push(oversize, sizeof(oversize));
  port.push(wire.bytes, wire.length);
  bool saw_dlc = false;
  saw_frame = false;
  for (int i = 0; i < 20; i++) {
    const rover::RX_RETURN_CODES status = link.updateRx();
    if (status == rover::RX_RETURN_CODES::DLC_OVER_CAPACITY) {
      saw_dlc = true;
    }
    if (link.getFrame(out)) {
      saw_frame = true;
    }
  }
  EXPECT(saw_dlc);
  EXPECT(saw_frame);
  EXPECT(out.ID == 0x04);
}

void testByteWatchdog() {
  g_now_us = 1000;
  MemoryPort port;
  rover::TransportLink link(port, testMicros);
  const uint8_t start[] = {0xFF, 0x01};
  port.push(start, sizeof(start));
  EXPECT(link.updateRx() == rover::RX_RETURN_CODES::START_RECEIVED);
  EXPECT(link.updateRx() == rover::RX_RETURN_CODES::TYPE_RECEIVED);

  g_now_us += rover::MSG_WDT_TIMEOUT_US;
  EXPECT(link.updateRx() != rover::RX_RETURN_CODES::MSG_TIMEOUT_ERROR);
  g_now_us += 1;
  EXPECT(link.updateRx() == rover::RX_RETURN_CODES::MSG_TIMEOUT_ERROR);
  // The error state spends one extra service call before hunting for START.
  EXPECT(link.updateRx() == rover::RX_RETURN_CODES::UNINITIALIZED);

  const uint8_t payload[] = {0x01};
  rover::Frame good = makeFrame(0x22, rover::TRANSPORT_ACK_TYPE::NACK, 0x09, payload, 1);
  rover::WireBuffer wire;
  EXPECT(rover::encodeFrame(good, wire));
  port.push(wire.bytes, wire.length);
  rover::Frame out;
  bool saw = false;
  bool saw_tx = false;
  for (int i = 0; i < 12; i++) {
    link.updateRx();
    if (link.updateTx() == rover::TX_RETURN_CODES::TX_ACK_TRANSMISSION_SUCCESS) {
      saw_tx = true;
    }
    if (link.getFrame(out)) {
      saw = true;
    }
  }
  EXPECT(saw);
  EXPECT(out.ACK == rover::TRANSPORT_ACK_TYPE::NACK);
  EXPECT(!saw_tx);
  EXPECT(port.written.empty());
}

void testSendRetryAndAck() {
  g_now_us = 5000;
  g_ack_callbacks = 0;
  MemoryPort port;
  rover::TransportLink link(port, testMicros);
  link.onAckValidated(onAck);

  EXPECT(link.packetId() == 0x01);
  EXPECT(link.queueMessage(0x11, rover::TRANSPORT_ACK_TYPE::ACK_REQUEST, 0, 0));
  EXPECT(link.updateTx() == rover::TX_RETURN_CODES::TX_TRANSMISSION_SUCCESS);
  EXPECT(link.packetId() == 0x01);
  const size_t first_len = port.written.size();
  EXPECT(first_len == 6);
  EXPECT(port.written[0] == 0xFF);
  EXPECT(port.written[1] == 0x11);
  EXPECT(port.written[2] == rover::TRANSPORT_ACK_TYPE::ACK_REQUEST);
  EXPECT(port.written[3] == 0x01);

  g_now_us += 100;
  link.updateTx();  // SUCCESS -> IDLE, assigns the next id
  EXPECT(link.packetId() == 0x02);
  EXPECT(link.txLatency() == 100);

  g_now_us += rover::ACK_WDT_TIMEOUT_US;
  link.updateTx();  // watchdog arms RETRY
  EXPECT(port.written.size() == first_len);
  EXPECT(link.updateTx() == rover::TX_RETURN_CODES::RESENDING_MSG);
  EXPECT(port.written.size() == first_len * 2);
  EXPECT(memcmp(port.written.data(), port.written.data() + first_len, first_len) == 0);

  // Matching ACK stops further resends.
  rover::Frame ack = makeFrame(0x11, rover::TRANSPORT_ACK_TYPE::ACK_RESPONSE, 0x01, 0, 0);
  rover::WireBuffer wire;
  EXPECT(rover::encodeFrame(ack, wire));
  port.push(wire.bytes, wire.length);
  for (uint8_t i = 0; i < wire.length; i++) {
    link.updateRx();
  }
  link.updateTx();
  EXPECT(g_ack_callbacks == 1);
  const size_t after_ack = port.written.size();
  g_now_us += rover::ACK_WDT_TIMEOUT_US + 1;
  link.updateTx();
  link.updateTx();
  EXPECT(port.written.size() == after_ack);
}

// After TX_MAX_RETRIES resends the link reports failure, then a later
// acknowledged send is allowed to retry. The old state machine left
// pending.failed set, so the ack watchdog never armed again.
void testRetryGivesUpThenNextSendCanRetry() {
  g_now_us = 100;
  MemoryPort port;
  rover::TransportLink link(port, testMicros);
  EXPECT(link.queueMessage(0x11, rover::TRANSPORT_ACK_TYPE::ACK_REQUEST, 0, 0));
  link.updateTx();
  link.updateTx();

  for (int attempt = 0; attempt < rover::TX_MAX_RETRIES; attempt++) {
    g_now_us += rover::ACK_WDT_TIMEOUT_US + 1;
    link.updateTx();
    EXPECT(link.updateTx() == rover::TX_RETURN_CODES::RESENDING_MSG);
  }
  g_now_us += rover::ACK_WDT_TIMEOUT_US + 1;
  link.updateTx();
  EXPECT(link.updateTx() == rover::TX_RETURN_CODES::TX_TRANSMISSION_ERROR);
  // 1 original + 3 resends.
  EXPECT(port.written.size() == 6 * 4);

  port.written.clear();
  EXPECT(link.queueMessage(0x12, rover::TRANSPORT_ACK_TYPE::ACK_REQUEST, 0, 0));
  // FAILED is retired on the next service, then the new frame can go out.
  link.updateTx();
  EXPECT(link.updateTx() == rover::TX_RETURN_CODES::TX_TRANSMISSION_SUCCESS);
  EXPECT(port.written.size() == 6);
  EXPECT(port.written[1] == 0x12);

  g_now_us += 100;
  link.updateTx();
  g_now_us += rover::ACK_WDT_TIMEOUT_US + 1;
  link.updateTx();
  EXPECT(link.updateTx() == rover::TX_RETURN_CODES::RESENDING_MSG);
  EXPECT(port.written.size() == 12);
}

void testPriorityAckBeforeNormal() {
  MemoryPort port;
  rover::TransportLink link(port, testMicros);
  const uint8_t payload[] = {0x34, 0x12};
  EXPECT(link.queueMessage(0x11, rover::TRANSPORT_ACK_TYPE::NORMAL_FRAME, 2, payload));
  EXPECT(link.queueMessage(0x01, rover::TRANSPORT_ACK_TYPE::ACK_RESPONSE, 2, payload));
  EXPECT(link.updateTx() == rover::TX_RETURN_CODES::TX_ACK_TRANSMISSION_SUCCESS);
  EXPECT(port.written.size() == 6);
  EXPECT(port.written[1] == 0x01);
  EXPECT(port.written[2] == rover::TRANSPORT_ACK_TYPE::ACK_RESPONSE);
  EXPECT(port.written[4] == 0);

  link.updateTx();
  EXPECT(link.updateTx() == rover::TX_RETURN_CODES::TX_TRANSMISSION_SUCCESS);
  EXPECT(port.written.size() == 6 + 8);
  EXPECT(port.written[7] == 0x11);
  EXPECT(port.written[10] == 2);
  EXPECT(port.written[11] == 0x34);
  EXPECT(port.written[12] == 0x12);
}

void testFaultChangesCrcByte() {
  MemoryPort port;
  rover::TransportLink link(port, testMicros);
  link.setTxFault(rover::TX_FAULT_MODE::CRC_CHANGE, 0x00);
  EXPECT(link.queueMessage(0x11, rover::TRANSPORT_ACK_TYPE::NORMAL_FRAME, 0, 0));
  link.updateTx();
  EXPECT(port.written.size() == 6);
  EXPECT(port.written[5] == 0x00);
  rover::Frame decoded;
  EXPECT(rover::decodeFrame(port.written.data(), 6, decoded) == rover::DECODE_BAD_CRC);

  // The fault is one-shot. An ACK built with packAck is not passed through it.
  port.written.clear();
  EXPECT(link.queueMessage(0x11, rover::TRANSPORT_ACK_TYPE::ACK_RESPONSE, 0, 0));
  link.updateTx();  // retire SUCCESS from the faulted send
  EXPECT(link.updateTx() == rover::TX_RETURN_CODES::TX_ACK_TRANSMISSION_SUCCESS);
  EXPECT(rover::decodeFrame(port.written.data(), static_cast<uint8_t>(port.written.size()),
                            decoded) == rover::DECODE_OK);
}

class WideCountPort : public rover::IBytePort {
 public:
  int reported = 0;
  int stored = -1;

  void writeByte(uint8_t) {}

  int available() { return reported; }

  int readByte() {
    if (stored < 0) {
      return -1;
    }
    const int value = stored;
    stored = -1;
    if (reported > 0) {
      reported--;
    }
    return value;
  }
};

// available() == 256 must still deliver a byte. The old uart_available()
// returned uint8_t, so 256 became 0 and the receiver waited forever.
void testAvailableAbove255() {
  WideCountPort port;
  rover::TransportLink link(port, testMicros);
  port.stored = 0xFF;
  port.reported = 256;
  EXPECT(link.updateRx() == rover::RX_RETURN_CODES::START_RECEIVED);

  port.stored = 0x11;
  port.reported = 300;
  EXPECT(link.updateRx() == rover::RX_RETURN_CODES::TYPE_RECEIVED);

  port.stored = 0x01;
  port.reported = 255;
  EXPECT(link.updateRx() == rover::RX_RETURN_CODES::ACK_REQUEST_RECEIVED);
}

// Fault DLC_OVER_MAX_CAPACITY stores 7 in the DLC field. Transmit must not
// read payload[6], which is past the array (the CRC member, when packed).
// That overread would emit 13 bytes. The clamped frame is 12.
void testDlc7TransmitDoesNotOverread() {
  MemoryPort port;
  rover::TransportLink link(port, testMicros);
  const uint8_t payload[] = {0xAB};
  link.setTxFault(rover::TX_FAULT_MODE::DLC_OVER_MAX_CAPACITY, 0);
  EXPECT(link.queueMessage(0x11, rover::TRANSPORT_ACK_TYPE::NORMAL_FRAME, 1, payload));
  EXPECT(link.updateTx() == rover::TX_RETURN_CODES::TX_TRANSMISSION_SUCCESS);

  rover::Frame before_fault = makeFrame(0x11, rover::TRANSPORT_ACK_TYPE::NORMAL_FRAME, 0x01, payload, 1);
  const uint8_t crc = rover::crc8OfFrame(before_fault);

  EXPECT(port.written.size() == 12);
  EXPECT(port.written[0] == 0xFF);
  EXPECT(port.written[1] == 0x11);
  EXPECT(port.written[4] == 7);
  EXPECT(port.written[5] == 0xAB);
  EXPECT(port.written[6] == 0x00);
  EXPECT(port.written[10] == 0x00);
  EXPECT(port.written[11] == crc);
}

void testEsp32PinDefaultsAndOverride() {
  EXPECT(ROVER_TRANSPORT_RX_PIN == 26);
  EXPECT(ROVER_TRANSPORT_TX_PIN == 27);
  EXPECT(rover::esp32LinkPinsAllowed(ROVER_TRANSPORT_RX_PIN, ROVER_TRANSPORT_TX_PIN));
  EXPECT(rover::esp32LinkPinsAllowed(16, 17));
  EXPECT(!rover::esp32PinAllowed(6));
  EXPECT(!rover::esp32PinAllowed(11));
  EXPECT(!rover::esp32LinkPinsAllowed(9, 10));
  EXPECT(!rover::esp32LinkPinsAllowed(26, 11));
  EXPECT(!rover::esp32LinkPinsAllowed(-1, 27));
  EXPECT(rover::esp32PinAllowed(34));
  EXPECT(rover::esp32PinAllowed(39));
  EXPECT(rover::esp32LinkPinsAllowed(34, 27));
  EXPECT(rover::esp32LinkPinsAllowed(39, 26));
  EXPECT(!rover::esp32TxPinAllowed(34));
  EXPECT(!rover::esp32TxPinAllowed(39));
  EXPECT(!rover::esp32LinkPinsAllowed(26, 34));
  EXPECT(!rover::esp32LinkPinsAllowed(26, 39));
  EXPECT(rover::esp32TxPinAllowed(33));
}

void testNullPayloadRejected() {
  MemoryPort port;
  rover::TransportLink link(port, testMicros);
  EXPECT(!link.queueMessage(0x11, rover::TRANSPORT_ACK_TYPE::NORMAL_FRAME, 1, 0));
  link.updateTx();
  EXPECT(port.written.empty());
}

void testTwoBoards() {
  g_now_us = 1000;
  g_ack_callbacks = 0;
  std::deque<uint8_t> a_to_b;
  std::deque<uint8_t> b_to_a;
  CrossPort port_a(&a_to_b, &b_to_a);
  CrossPort port_b(&b_to_a, &a_to_b);
  rover::TransportLink board_a(port_a, testMicros);
  rover::TransportLink board_b(port_b, testMicros);
  board_a.onAckValidated(onAck);

  const uint8_t speed[] = {0xE8, 0x03};
  EXPECT(board_a.queueMessage(0x11, rover::TRANSPORT_ACK_TYPE::ACK_REQUEST, 2, speed));

  bool b_got_frame = false;
  rover::Frame received;
  for (int i = 0; i < 40; i++) {
    board_a.updateRx();
    board_a.updateTx();
    board_b.updateRx();
    board_b.updateTx();
    if (board_b.getFrame(received)) {
      b_got_frame = true;
    }
  }
  EXPECT(b_got_frame);
  EXPECT(received.TYPE == 0x11);
  EXPECT(received.ACK == rover::TRANSPORT_ACK_TYPE::ACK_REQUEST);
  EXPECT(received.DLC == 2);
  EXPECT(received.payload[0] == 0xE8);
  EXPECT(received.payload[1] == 0x03);
  EXPECT(g_ack_callbacks == 1);
  EXPECT(!board_a.frameAvailable());
}

void testLoopbackTiming() {
  g_now_us = 0;
  rover::TimedLoopback loop(64, testMicros);
  loop.begin(115200);
  EXPECT(loop.byteTimeUs() == 86);
  EXPECT(loop.capacity() == 64);

  loop.writeByte(0x10);
  loop.writeByte(0x20);
  loop.writeByte(0x30);
  loop.update();
  EXPECT(loop.available() == 0);

  g_now_us = 1000000;
  loop.update();
  EXPECT(loop.available() == 1);
  loop.update();
  loop.update();
  EXPECT(loop.available() == 3);
  EXPECT(loop.readByte() == 0x10);
  EXPECT(loop.readByte() == 0x20);
  EXPECT(loop.readByte() == 0x30);
  EXPECT(loop.readByte() == -1);

  rover::TimedLoopback tiny(4, testMicros);
  tiny.begin(115200);
  tiny.writeByte(1);
  tiny.writeByte(2);
  tiny.writeByte(3);
  tiny.writeByte(4);  // usable depth is capacity - 1
  g_now_us = 0;
  // Force the first transfer by a large timestamp, one byte per update.
  g_now_us = 86;
  int moved = 0;
  for (int i = 0; i < 6; i++) {
    const int before = tiny.available();
    tiny.update();
    if (tiny.available() != before) {
      moved++;
    }
    g_now_us += 86;
  }
  EXPECT(moved == 3);
}

}  // namespace

int main() {
  testKnownVectors();
  testStreamingLogFrame();
  testAckRequestAutoResponse();
  testPayloadCanContainStartByte();
  testRejectsAndResyncs();
  testByteWatchdog();
  testSendRetryAndAck();
  testRetryGivesUpThenNextSendCanRetry();
  testPriorityAckBeforeNormal();
  testFaultChangesCrcByte();
  testAvailableAbove255();
  testDlc7TransmitDoesNotOverread();
  testEsp32PinDefaultsAndOverride();
  testNullPayloadRejected();
  testTwoBoards();
  testLoopbackTiming();

  if (g_failures == 0) {
    printf("All transport tests passed\n");
    return 0;
  }
  printf("%d assertion(s) failed\n", g_failures);
  return 1;
}
