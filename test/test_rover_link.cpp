// Host checks for the RoverLink framing, ack, and retry behaviour.
// Reference frames are from the rover serial log (tracked_rover main,
// commit 99be3349e7c7fb0b4143e90a674359c7a82ec080, lines 1-5). The log
// prints hex without leading zeros, so "1" is 0x01.

#include <stdio.h>
#include <string.h>

#include <deque>
#include <vector>

#include "RoverLink.h"

uint32_t g_test_micros = 0;

namespace {

int g_failures = 0;
int g_acks = 0;

void onAck() { g_acks++; }

#define EXPECT(cond)                                              \
  do {                                                            \
    if (!(cond)) {                                                \
      printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
      g_failures++;                                               \
    }                                                             \
  } while (0)

class MemorySerial : public HardwareSerial {
 public:
  std::vector<uint8_t> written;
  std::deque<uint8_t> incoming;

  int available() override { return static_cast<int>(incoming.size()); }

  int read() override {
    if (incoming.empty()) {
      return -1;
    }
    const uint8_t byte = incoming.front();
    incoming.pop_front();
    return byte;
  }

  size_t write(uint8_t byte) override {
    written.push_back(byte);
    return 1;
  }

  void push(const uint8_t* bytes, size_t length) {
    for (size_t i = 0; i < length; i++) {
      incoming.push_back(bytes[i]);
    }
  }
};

class CrossSerial : public HardwareSerial {
 public:
  std::deque<uint8_t>* tx;
  std::deque<uint8_t>* rx;

  CrossSerial(std::deque<uint8_t>* txQueue, std::deque<uint8_t>* rxQueue)
      : tx(txQueue), rx(rxQueue) {}

  int available() override { return static_cast<int>(rx->size()); }

  int read() override {
    if (rx->empty()) {
      return -1;
    }
    const uint8_t byte = rx->front();
    rx->pop_front();
    return byte;
  }

  size_t write(uint8_t byte) override {
    tx->push_back(byte);
    return 1;
  }
};

// Reports a count above 255 so a uint8_t available() would look empty.
class WideSerial : public HardwareSerial {
 public:
  int reported = 0;
  int stored = -1;

  int available() override { return reported; }

  int read() override {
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

  size_t write(uint8_t) override { return 1; }
};

void expectTail(const std::vector<uint8_t>& written, const uint8_t* frame, size_t length) {
  EXPECT(written.size() >= length);
  if (written.size() >= length) {
    EXPECT(memcmp(written.data() + written.size() - length, frame, length) == 0);
  }
}

void testConfigDefaults() {
  RoverLinkConfig cfg;
  EXPECT(cfg.baud == 250000);
  EXPECT(cfg.rxPin == 26);
  EXPECT(cfg.txPin == 27);
  EXPECT(cfg.retries == 3);
  EXPECT(cfg.retryMs == 65);
  EXPECT(cfg.byteGapMs == 35);
  EXPECT(roverEsp32PinsOk(cfg.rxPin, cfg.txPin));
  EXPECT(roverEsp32PinsOk(16, 17));
  EXPECT(roverEsp32PinsOk(34, 27));
  EXPECT(roverEsp32PinsOk(39, 26));
  EXPECT(roverEsp32PinOk(34));
  EXPECT(roverEsp32PinOk(39));
  EXPECT(roverEsp32TxOk(33));
  EXPECT(!roverEsp32PinOk(6));
  EXPECT(!roverEsp32PinOk(11));
  EXPECT(!roverEsp32PinOk(-1));
  EXPECT(!roverEsp32PinsOk(9, 10));
  EXPECT(!roverEsp32PinsOk(26, 11));
  EXPECT(!roverEsp32TxOk(34));
  EXPECT(!roverEsp32TxOk(39));
  EXPECT(!roverEsp32PinsOk(26, 34));
  EXPECT(!roverEsp32PinsOk(26, 39));
}

void testBeginOnMegaIgnoresPins() {
  HardwareSerial serial;
  RoverLink link(serial);
  link.setBaud(9600);
  RoverLinkConfig cfg;
  cfg.baud = 250000;
  cfg.rxPin = 9;  // illegal on ESP32, unused on the Mega
  cfg.txPin = 10;
  EXPECT(link.begin(cfg));
  EXPECT(serial.begun);
  EXPECT(!serial.fourArgBegin);
  EXPECT(serial.baud == 250000);
  EXPECT(link.config().rxPin == 9);

  EXPECT(!link.setPins(9, 10));
  EXPECT(link.config().rxPin == 9);  // rejected, previous value kept
  EXPECT(!serial.fourArgBegin);

  EXPECT(link.setPins(16, 17));
  EXPECT(link.config().rxPin == 16);
  EXPECT(link.config().txPin == 17);
  EXPECT(!serial.fourArgBegin);

  link.setBaud(115200);
  EXPECT(serial.baud == 115200);
  EXPECT(!serial.fourArgBegin);
}

void testKnownVectors() {
  const uint8_t ackReq[] = {0xFF, 0x01, 0x01, 0x01, 0x00, 0x68};
  const uint8_t ackRsp[] = {0xFF, 0x01, 0x02, 0x01, 0x00, 0xD5};
  const uint8_t loggedA[] = {0xFF, 0x8C, 0x01, 0x04, 0x01, 0x22, 0x47};
  const uint8_t loggedB[] = {0xFF, 0xBC, 0x00, 0x03, 0x01, 0x45, 0x23};

  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());

  EXPECT(link.send(0x01, nullptr, 0, ROVER_ACK_REQUEST));
  EXPECT(link.update() == ROVER_OK);
  expectTail(serial.written, ackReq, sizeof(ackReq));

  EXPECT(link.send(0x00));  // id 2, only here so the next ids match the log
  EXPECT(link.update() == ROVER_OK);

  const uint8_t payloadB[] = {0x45};
  EXPECT(link.send(0xBC, payloadB, 1, ROVER_ACK_NORMAL));
  EXPECT(link.update() == ROVER_OK);
  expectTail(serial.written, loggedB, sizeof(loggedB));

  const uint8_t payloadA[] = {0x22};
  EXPECT(link.send(0x8C, payloadA, 1, ROVER_ACK_REQUEST));
  EXPECT(link.update() == ROVER_OK);
  expectTail(serial.written, loggedA, sizeof(loggedA));

  // Receiving the same bytes yields the same fields, and a request is answered.
  MemorySerial rxSerial;
  RoverLink rx(rxSerial);
  EXPECT(rx.begin());
  rxSerial.push(ackReq, sizeof(ackReq));
  EXPECT(rx.update() == ROVER_OK);
  EXPECT(rx.available());
  RoverFrame frame;
  EXPECT(rx.read(frame));
  EXPECT(frame.type == 0x01);
  EXPECT(frame.ack == ROVER_ACK_REQUEST);
  EXPECT(frame.id == 0x01);
  EXPECT(frame.length == 0);
  EXPECT(frame.crc == 0x68);
  expectTail(rxSerial.written, ackRsp, sizeof(ackRsp));

  rxSerial.written.clear();
  rxSerial.push(ackRsp, sizeof(ackRsp));
  EXPECT(rx.update() == ROVER_OK);
  EXPECT(!rx.available());
  EXPECT(rxSerial.written.empty());

  rxSerial.push(loggedB, sizeof(loggedB));
  EXPECT(rx.update() == ROVER_OK);
  EXPECT(rx.read(frame));
  EXPECT(frame.type == 0xBC);
  EXPECT(frame.ack == ROVER_ACK_NORMAL);
  EXPECT(frame.id == 0x03);
  EXPECT(frame.length == 1);
  EXPECT(frame.data[0] == 0x45);
  EXPECT(frame.crc == 0x23);
}

void testPayloadCanContainStartByte() {
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  const uint8_t payload[] = {0xFF, 0x00, 0xFF};
  EXPECT(link.send(0x11, payload, 3));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 9);
  EXPECT(serial.written[0] == ROVER_START);
  EXPECT(serial.written[5] == 0xFF);
  EXPECT(serial.written[7] == 0xFF);

  MemorySerial rxSerial;
  RoverLink rx(rxSerial);
  EXPECT(rx.begin());
  rxSerial.push(serial.written.data(), serial.written.size());
  EXPECT(rx.update() == ROVER_OK);
  RoverFrame frame;
  EXPECT(rx.read(frame));
  EXPECT(frame.length == 3);
  EXPECT(frame.data[0] == 0xFF);
  EXPECT(frame.data[2] == 0xFF);
  EXPECT(!rx.available());
}

void testRejectsBadFramesThenResyncs() {
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());

  const uint8_t junk[] = {0x00, 0x11, 0x22};
  const uint8_t badAck[] = {0xFF, 0x01, 0x04};  // 0x04 is not a defined ack
  const uint8_t good[] = {0xFF, 0xBC, 0x00, 0x03, 0x01, 0x45, 0x23};
  serial.push(junk, sizeof(junk));
  serial.push(badAck, sizeof(badAck));
  serial.push(good, sizeof(good));

  RoverFrame frame;
  frame.type = 0xAB;
  EXPECT(link.update() == ROVER_ERR_ACK);
  EXPECT(link.read(frame));
  EXPECT(frame.type == 0xBC);
  EXPECT(frame.data[0] == 0x45);
}

void testRejectsBadFramesInOneUpdate() {
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  const uint8_t oversize[] = {0xFF, 0x01, 0x00, 0x01, 0x07};
  const uint8_t good[] = {0xFF, 0xBC, 0x00, 0x03, 0x01, 0x45, 0x23};
  serial.push(oversize, sizeof(oversize));
  serial.push(good, sizeof(good));
  EXPECT(link.update() == ROVER_ERR_LENGTH);
  RoverFrame frame;
  EXPECT(link.read(frame));
  EXPECT(frame.id == 0x03);
  EXPECT(frame.data[0] == 0x45);

  uint8_t badCrc[sizeof(good)];
  memcpy(badCrc, good, sizeof(good));
  badCrc[sizeof(badCrc) - 1] ^= 0x01;
  serial.push(badCrc, sizeof(badCrc));
  EXPECT(link.update() == ROVER_ERR_CRC);
  EXPECT(!link.available());
  frame.type = 0xAB;
  EXPECT(!link.read(frame));
  EXPECT(frame.type == 0xAB);
}

void testByteGap() {
  g_test_micros = 5000;
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  const uint8_t partial[] = {0xFF, 0x01};
  serial.push(partial, sizeof(partial));
  EXPECT(link.update() == ROVER_OK);

  g_test_micros += 35000;  // exactly the limit: still inside the frame
  EXPECT(link.update() == ROVER_OK);
  g_test_micros += 1;
  EXPECT(link.update() == ROVER_ERR_GAP);

  // Build a real NACK with a sender so the CRC is the library's CRC.
  MemorySerial senderPort;
  RoverLink sender(senderPort);
  EXPECT(sender.begin());
  const uint8_t payload[] = {0x01};
  EXPECT(sender.send(0x22, payload, 1, ROVER_ACK_NACK));
  EXPECT(sender.update() == ROVER_OK);
  serial.push(senderPort.written.data(), senderPort.written.size());

  EXPECT(link.update() == ROVER_OK);
  RoverFrame frame;
  EXPECT(link.read(frame));
  EXPECT(frame.ack == ROVER_ACK_NACK);
  EXPECT(frame.type == 0x22);
  EXPECT(serial.written.empty());  // a NACK is not confirmed
}

void testCustomGapAndRetries() {
  g_test_micros = 1000;
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  link.setByteGap(1);
  link.setRetries(1, 10);

  const uint8_t partial[] = {0xFF, 0x01};
  serial.push(partial, sizeof(partial));
  link.update();
  g_test_micros += 1000;
  EXPECT(link.update() == ROVER_OK);
  g_test_micros += 1;
  EXPECT(link.update() == ROVER_ERR_GAP);

  g_acks = 0;
  link.onAck(onAck);
  EXPECT(link.send(0x11, nullptr, 0, ROVER_ACK_REQUEST));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 6);

  g_test_micros += 10000;
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 6);
  g_test_micros += 1;
  EXPECT(link.update() == ROVER_OK);  // the one allowed resend
  EXPECT(serial.written.size() == 12);
  g_test_micros += 10001;
  EXPECT(link.update() == ROVER_ERR_NO_ACK);
  EXPECT(serial.written.size() == 12);

  serial.written.clear();
  EXPECT(link.send(0x12, nullptr, 0, ROVER_ACK_REQUEST));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 6);
  EXPECT(serial.written[1] == 0x12);
  g_test_micros += 10001;
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 12);
}

void testRetryThenAck() {
  g_test_micros = 1000;
  g_acks = 0;
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  link.onAck(onAck);

  EXPECT(link.send(0x11, nullptr, 0, ROVER_ACK_REQUEST));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 6);
  EXPECT(serial.written[0] == ROVER_START);
  EXPECT(serial.written[1] == 0x11);
  EXPECT(serial.written[2] == ROVER_ACK_REQUEST);
  EXPECT(serial.written[3] == 0x01);

  g_test_micros = 1000 + 65000;  // exactly 65 ms: do not resend yet
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 6);
  g_test_micros = 1000 + 65001;
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 12);
  EXPECT(memcmp(serial.written.data(), serial.written.data() + 6, 6) == 0);

  MemorySerial peerPort;
  RoverLink peer(peerPort);
  EXPECT(peer.begin());
  peerPort.push(serial.written.data(), 6);  // the original request
  EXPECT(peer.update() == ROVER_OK);
  serial.push(peerPort.written.data(), peerPort.written.size());
  EXPECT(link.update() == ROVER_OK);
  EXPECT(g_acks == 1);

  const size_t afterAck = serial.written.size();
  g_test_micros += 65001;
  EXPECT(link.update() == ROVER_OK);
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == afterAck);

  // A normal frame is not retried.
  serial.written.clear();
  EXPECT(link.send(0x11));
  EXPECT(link.update() == ROVER_OK);
  const size_t once = serial.written.size();
  g_test_micros += 65001UL * 5;
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == once);
}

void testGivesUpThenNextSendCanRetry() {
  g_test_micros = 100;
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  EXPECT(link.send(0x11, nullptr, 0, ROVER_ACK_REQUEST));
  EXPECT(link.update() == ROVER_OK);

  for (int attempt = 0; attempt < 3; attempt++) {
    g_test_micros += 65001;
    EXPECT(link.update() == ROVER_OK);
  }
  g_test_micros += 65001;
  EXPECT(link.update() == ROVER_ERR_NO_ACK);
  EXPECT(serial.written.size() == 6 * 4);  // original + 3 resends

  serial.written.clear();
  EXPECT(link.send(0x12, nullptr, 0, ROVER_ACK_REQUEST));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 6);
  EXPECT(serial.written[1] == 0x12);
  g_test_micros += 65001;
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 12);
}

void testMismatchedAckDoesNotFinishTheSend() {
  g_test_micros = 2000;
  g_acks = 0;
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  link.onAck(onAck);

  EXPECT(link.send(0x11, nullptr, 0, ROVER_ACK_REQUEST));  // id 1
  EXPECT(link.update() == ROVER_OK);
  std::vector<uint8_t> first(serial.written.begin(), serial.written.end());

  EXPECT(link.send(0x11, nullptr, 0, ROVER_ACK_REQUEST));  // id 2 replaces the wait
  EXPECT(link.update() == ROVER_OK);

  MemorySerial peerPort;
  RoverLink peer(peerPort);
  EXPECT(peer.begin());
  peerPort.push(first.data(), first.size());
  EXPECT(peer.update() == ROVER_OK);  // response to id 1

  serial.push(peerPort.written.data(), peerPort.written.size());
  EXPECT(link.update() == ROVER_OK);
  EXPECT(g_acks == 0);

  g_test_micros += 65001;
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 18);  // id1 + id2 + resend of id2
  EXPECT(serial.written[serial.written.size() - 3] == 0x02);
}

void testAckReplyGoesOutBeforeQueuedMessage() {
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  const uint8_t payload[] = {0x34, 0x12};
  EXPECT(link.send(0x11, payload, 2));

  const uint8_t request[] = {0xFF, 0x01, 0x01, 0x01, 0x00, 0x68};
  const uint8_t response[] = {0xFF, 0x01, 0x02, 0x01, 0x00, 0xD5};
  serial.push(request, sizeof(request));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == sizeof(response));
  EXPECT(memcmp(serial.written.data(), response, sizeof(response)) == 0);

  RoverFrame frame;
  EXPECT(link.read(frame));
  EXPECT(frame.ack == ROVER_ACK_REQUEST);

  EXPECT(link.update() == ROVER_OK);  // the queued user frame
  EXPECT(serial.written.size() == sizeof(response) + 8);
  EXPECT(serial.written[7] == 0x11);
  EXPECT(serial.written[10] == 2);
  EXPECT(serial.written[11] == 0x34);
  EXPECT(serial.written[12] == 0x12);
}

void testSendValidation() {
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  EXPECT(!link.send(0x11, nullptr, 1));
  EXPECT(!link.send(0x11, nullptr, 7));
  const uint8_t payload[] = {1, 2, 3, 4, 5, 6, 7};
  EXPECT(!link.send(0x11, payload, 7));
  EXPECT(link.send(0x11, payload, 6));
  EXPECT(!link.send(0x11, payload, 1));  // slot still full
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 12);
  EXPECT(link.send(0x11));
  EXPECT(!link.send(0x22, nullptr, 0, 9));
  EXPECT(link.update() == ROVER_OK);
}

void testAvailableAbove255() {
  g_test_micros = 1000;
  WideSerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  serial.stored = 0xFF;
  serial.reported = 256;
  EXPECT(link.update() == ROVER_OK);

  // The start byte was taken. With no more bytes, the gap timer can fire.
  // If 256 had been treated as 0, we would still be waiting for a start.
  g_test_micros += 35001;
  EXPECT(link.update() == ROVER_ERR_GAP);
}

void testTwoBoards() {
  g_test_micros = 1000;
  g_acks = 0;
  std::deque<uint8_t> aToB;
  std::deque<uint8_t> bToA;
  CrossSerial portA(&aToB, &bToA);
  CrossSerial portB(&bToA, &aToB);
  RoverLink boardA(portA);
  RoverLink boardB(portB);
  EXPECT(boardA.begin());
  EXPECT(boardB.begin());
  boardA.onAck(onAck);

  const uint8_t speed[] = {0xE8, 0x03};
  EXPECT(boardA.send(0x11, speed, 2, ROVER_ACK_REQUEST));

  bool got = false;
  RoverFrame received;
  for (int i = 0; i < 6; i++) {
    boardA.update();
    boardB.update();
    if (boardB.read(received)) {
      got = true;
    }
  }
  EXPECT(got);
  EXPECT(received.type == 0x11);
  EXPECT(received.ack == ROVER_ACK_REQUEST);
  EXPECT(received.length == 2);
  EXPECT(received.data[0] == 0xE8);
  EXPECT(received.data[1] == 0x03);
  EXPECT(g_acks == 1);
  EXPECT(!boardA.available());
}

void testSecondFrameWaitsUntilTheFirstIsRead() {
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  const uint8_t firstByte[] = {0x01};
  const uint8_t secondByte[] = {0x02};
  EXPECT(link.send(0x10, firstByte, 1));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(link.send(0x20, secondByte, 1));
  EXPECT(link.update() == ROVER_OK);

  MemorySerial rxSerial;
  RoverLink rx(rxSerial);
  EXPECT(rx.begin());
  rxSerial.push(serial.written.data(), serial.written.size());
  EXPECT(rx.update() == ROVER_OK);
  RoverFrame frame;
  EXPECT(rx.read(frame));
  EXPECT(frame.type == 0x10);
  EXPECT(frame.data[0] == 0x01);
  EXPECT(!rx.available());
  EXPECT(rx.update() == ROVER_OK);
  EXPECT(rx.read(frame));
  EXPECT(frame.type == 0x20);
  EXPECT(frame.data[0] == 0x02);
}

int bitsDifferent(uint8_t a, uint8_t b) {
  int bits = 0;
  uint8_t x = static_cast<uint8_t>(a ^ b);
  while (x != 0) {
    bits += (x & 1);
    x = static_cast<uint8_t>(x >> 1);
  }
  return bits;
}

void testFaultsStayOffUntilAsked() {
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  RoverFaultStats stats = link.faultStats();
  EXPECT(!stats.active);
  EXPECT(stats.applied == 0);
  EXPECT(stats.remaining == 0);

  MemorySerial cleanPort;
  RoverLink clean(cleanPort);
  EXPECT(clean.begin());
  EXPECT(clean.send(0x11));
  EXPECT(clean.update() == ROVER_OK);
  EXPECT(link.send(0x11));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == cleanPort.written.size());
  EXPECT(memcmp(serial.written.data(), cleanPort.written.data(), serial.written.size()) == 0);

  RoverFaultConfig cfg;
  cfg.mode = ROVER_FAULT_CRC;
  cfg.value = 0xA5;
  link.setFaults(cfg);
  stats = link.faultStats();
  EXPECT(stats.active);
  EXPECT(stats.remaining == 1);
  cfg.mode = static_cast<RoverFault>(99);
  link.setFaults(cfg);
  EXPECT(!link.faultStats().active);
}

void testFaultCrcIsOneShotAndSkipsAckReplies() {
  const uint8_t request[] = {0xFF, 0x01, 0x01, 0x01, 0x00, 0x68};
  const uint8_t response[] = {0xFF, 0x01, 0x02, 0x01, 0x00, 0xD5};

  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  RoverFaultConfig cfg;
  cfg.mode = ROVER_FAULT_CRC;
  cfg.value = 0x00;
  link.setFaults(cfg);

  serial.push(request, sizeof(request));
  EXPECT(link.update() == ROVER_OK);
  expectTail(serial.written, response, sizeof(response));
  EXPECT(link.faultStats().applied == 0);
  EXPECT(link.faultStats().active);

  EXPECT(link.send(0x11));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.back() == 0x00);
  RoverFaultStats stats = link.faultStats();
  EXPECT(stats.applied == 1);
  EXPECT(!stats.active);

  const size_t before = serial.written.size();
  EXPECT(link.send(0x11));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.back() != 0x00);
  EXPECT(serial.written.size() == before + 6);
  EXPECT(link.faultStats().applied == 1);
}

void testFaultChangesTypeIdAndLengthOver() {
  MemorySerial cleanPort;
  RoverLink clean(cleanPort);
  EXPECT(clean.begin());
  const uint8_t payload[] = {0xAB};
  EXPECT(clean.send(0x11, payload, 1));
  EXPECT(clean.update() == ROVER_OK);

  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  RoverFaultConfig cfg;
  cfg.mode = ROVER_FAULT_TYPE;
  cfg.value = 0x5A;
  link.setFaults(cfg);
  EXPECT(link.send(0x11, payload, 1));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written[1] == 0x5A);
  EXPECT(serial.written.back() == cleanPort.written.back());

  cfg.mode = ROVER_FAULT_ID;
  cfg.value = 0x09;
  link.setFaults(cfg);
  g_acks = 0;
  link.onAck(onAck);
  EXPECT(link.send(0x11, nullptr, 0, ROVER_ACK_REQUEST));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written[serial.written.size() - 3] == 0x09);

  // The sender is waiting on id 9. An ack for id 1 must not finish the send.
  MemorySerial peerPort;
  RoverLink peer(peerPort);
  EXPECT(peer.begin());
  MemorySerial askPort;
  RoverLink ask(askPort);
  EXPECT(ask.begin());
  EXPECT(ask.send(0x11, nullptr, 0, ROVER_ACK_REQUEST));
  EXPECT(ask.update() == ROVER_OK);
  peerPort.push(askPort.written.data(), askPort.written.size());
  EXPECT(peer.update() == ROVER_OK);
  serial.push(peerPort.written.data(), peerPort.written.size());
  EXPECT(link.update() == ROVER_OK);
  EXPECT(g_acks == 0);
  EXPECT(link.faultStats().applied == 1);

  MemorySerial overCleanPort;
  RoverLink overClean(overCleanPort);
  EXPECT(overClean.begin());
  EXPECT(overClean.send(0x11, payload, 1));
  EXPECT(overClean.update() == ROVER_OK);

  MemorySerial overPort;
  RoverLink over(overPort);
  EXPECT(over.begin());
  cfg.mode = ROVER_FAULT_LENGTH_OVER;
  cfg.value = 0;
  over.setFaults(cfg);
  EXPECT(over.send(0x11, payload, 1));
  EXPECT(over.update() == ROVER_OK);
  EXPECT(overPort.written.size() == 12);
  EXPECT(overPort.written[4] == 7);
  EXPECT(overPort.written[5] == 0xAB);
  EXPECT(overPort.written[6] == 0x00);
  EXPECT(overPort.written[10] == 0x00);
  // Checksum was computed before the length was forced to 7.
  EXPECT(overPort.written[11] == overCleanPort.written.back());
}

void testFaultRateCountAndClear() {
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  RoverFaultConfig cfg;
  cfg.mode = ROVER_FAULT_CRC;
  cfg.value = 0xA5;
  cfg.every = 2;
  cfg.count = 0;  // stay on, every second send
  link.setFaults(cfg);

  for (int i = 1; i <= 4; i++) {
    EXPECT(link.send(0x11));
    EXPECT(link.update() == ROVER_OK);
    const bool faulted = (serial.written.back() == 0xA5);
    EXPECT(faulted == (i % 2 == 0));
  }
  RoverFaultStats stats = link.faultStats();
  EXPECT(stats.active);
  EXPECT(stats.applied == 2);
  EXPECT(stats.remaining == 0);

  link.clearFaults();
  stats = link.faultStats();
  EXPECT(!stats.active);
  EXPECT(stats.applied == 0);
  EXPECT(link.send(0x11));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.back() != 0xA5);

  cfg.every = 1;
  cfg.count = 2;
  link.setFaults(cfg);
  EXPECT(link.send(0x11));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.back() == 0xA5);
  EXPECT(link.send(0x11));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.back() == 0xA5);
  EXPECT(!link.faultStats().active);
  EXPECT(link.faultStats().applied == 2);
  EXPECT(link.send(0x11));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.back() != 0xA5);
}

void testFaultRandomModesAndEmptyPayload() {
  MemorySerial cleanPort;
  RoverLink clean(cleanPort);
  EXPECT(clean.begin());
  const uint8_t payload[] = {0x00, 0x00, 0x00};
  EXPECT(clean.send(0x11, payload, 3));
  EXPECT(clean.update() == ROVER_OK);

  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  link.setFaultSeed(0x12345678UL);
  RoverFaultConfig cfg;
  cfg.mode = ROVER_FAULT_DATA_BIT;
  link.setFaults(cfg);
  EXPECT(link.send(0x11, payload, 3));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == cleanPort.written.size());
  EXPECT(serial.written.back() == cleanPort.written.back());
  int changed = 0;
  int bits = 0;
  for (int i = 0; i < 3; i++) {
    const uint8_t got = serial.written[5 + i];
    if (got != 0x00) {
      changed++;
      bits += bitsDifferent(got, 0x00);
    }
  }
  EXPECT(changed == 1);
  EXPECT(bits == 1);

  link.setFaultSeed(0x12345678UL);
  cfg.mode = ROVER_FAULT_LENGTH;
  link.setFaults(cfg);
  serial.written.clear();
  EXPECT(link.send(0x11, payload, 3));
  EXPECT(link.update() == ROVER_OK);
  const uint8_t firstLength = serial.written[4];
  EXPECT(firstLength != 3);
  EXPECT(firstLength <= ROVER_MAX_DATA);
  link.setFaultSeed(0x12345678UL);
  link.setFaults(cfg);
  serial.written.clear();
  EXPECT(link.send(0x11, payload, 3));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written[4] == firstLength);

  MemorySerial dataCleanPort;
  RoverLink dataClean(dataCleanPort);
  EXPECT(dataClean.begin());
  EXPECT(dataClean.send(0x11, payload, 3));
  EXPECT(dataClean.update() == ROVER_OK);
  MemorySerial dataPort;
  RoverLink dataLink(dataPort);
  EXPECT(dataLink.begin());
  dataLink.setFaultSeed(1);
  cfg.mode = ROVER_FAULT_DATA;
  dataLink.setFaults(cfg);
  EXPECT(dataLink.send(0x11, payload, 3));
  EXPECT(dataLink.update() == ROVER_OK);
  EXPECT(dataPort.written.back() == dataCleanPort.written.back());
  int dataChanged = 0;
  for (int i = 0; i < 3; i++) {
    if (dataPort.written[5 + i] != 0x00) {
      dataChanged++;
    }
  }
  EXPECT(dataChanged == 1);

  MemorySerial bitCleanPort;
  RoverLink bitClean(bitCleanPort);
  EXPECT(bitClean.begin());
  EXPECT(bitClean.send(0x22));
  EXPECT(bitClean.update() == ROVER_OK);
  MemorySerial bitPort;
  RoverLink bitLink(bitPort);
  EXPECT(bitLink.begin());
  cfg.mode = ROVER_FAULT_CRC_BIT;
  bitLink.setFaults(cfg);
  EXPECT(bitLink.send(0x22));
  EXPECT(bitLink.update() == ROVER_OK);
  EXPECT(bitsDifferent(bitPort.written.back(), bitCleanPort.written.back()) == 1);

  // Empty payload: a data fault consumes the shot and leaves the bytes alone.
  MemorySerial emptyCleanPort;
  RoverLink emptyClean(emptyCleanPort);
  EXPECT(emptyClean.begin());
  EXPECT(emptyClean.send(0x33));
  EXPECT(emptyClean.update() == ROVER_OK);
  MemorySerial emptyPort;
  RoverLink emptyLink(emptyPort);
  EXPECT(emptyLink.begin());
  cfg.mode = ROVER_FAULT_DATA_BIT;
  emptyLink.setFaults(cfg);
  EXPECT(emptyLink.send(0x33));
  EXPECT(emptyLink.update() == ROVER_OK);
  EXPECT(emptyPort.written.size() == emptyCleanPort.written.size());
  EXPECT(memcmp(emptyPort.written.data(), emptyCleanPort.written.data(), emptyPort.written.size()) == 0);
  EXPECT(emptyLink.faultStats().applied == 1);
  EXPECT(!emptyLink.faultStats().active);
}

void testFaultedFrameIsWhatGetsRetried() {
  g_test_micros = 8000;
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  RoverFaultConfig cfg;
  cfg.mode = ROVER_FAULT_CRC;
  cfg.value = 0xA5;
  link.setFaults(cfg);
  EXPECT(link.send(0x11, nullptr, 0, ROVER_ACK_REQUEST));
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 6);
  EXPECT(serial.written[5] == 0xA5);
  g_test_micros += 65001;
  EXPECT(link.update() == ROVER_OK);
  EXPECT(serial.written.size() == 12);
  EXPECT(memcmp(serial.written.data(), serial.written.data() + 6, 6) == 0);
}

void testFifoTimingAndDepth() {
  g_test_micros = 0;
  RoverFifo fifo;
  EXPECT(fifo.capacity() == 64);
  fifo.begin(115200);
  EXPECT(fifo.byteTimeUs() == 86);
  fifo.write(0x10);
  fifo.write(0x20);
  fifo.write(0x30);
  fifo.update();
  EXPECT(fifo.available() == 0);

  g_test_micros = 1000000;
  fifo.update();
  EXPECT(fifo.available() == 1);
  fifo.update();
  fifo.update();
  EXPECT(fifo.available() == 3);
  EXPECT(fifo.peek() == 0x10);
  EXPECT(fifo.read() == 0x10);
  EXPECT(fifo.read() == 0x20);
  EXPECT(fifo.read() == 0x30);
  EXPECT(fifo.read() == -1);

  RoverFifo tiny(4);
  tiny.begin(115200);
  EXPECT(tiny.write(1) == 1);
  EXPECT(tiny.write(2) == 1);
  EXPECT(tiny.write(3) == 1);
  EXPECT(tiny.write(4) == 0);
  g_test_micros = 0;
  g_test_micros = 86;
  int moved = 0;
  for (int i = 0; i < 6; i++) {
    const int before = tiny.available();
    tiny.update();
    if (tiny.available() != before) {
      moved++;
    }
    g_test_micros += 86;
  }
  EXPECT(moved == 3);

  // A full receive ring holds the next transmit byte instead of dropping it.
  RoverFifo held(4);
  held.begin(1000000);  // 10 us per byte
  EXPECT(held.byteTimeUs() == 10);
  EXPECT(held.write(1) == 1);
  EXPECT(held.write(2) == 1);
  g_test_micros = 10;
  held.update();
  EXPECT(held.write(3) == 1);
  EXPECT(held.write(4) == 1);
  g_test_micros = 20;
  held.update();
  g_test_micros = 30;
  held.update();
  EXPECT(held.available() == 3);
  g_test_micros = 40;
  held.update();
  EXPECT(held.available() == 3);
  EXPECT(held.read() == 1);
  g_test_micros = 50;
  held.update();
  EXPECT(held.available() == 3);
  EXPECT(held.read() == 2);
  EXPECT(held.read() == 3);
  EXPECT(held.read() == 4);
}

void testFifoLoopbackWithFault() {
  g_test_micros = 1000;
  g_acks = 0;
  RoverFifo fifo(32);
  RoverLink link(fifo);
  RoverLinkConfig cfg;
  cfg.baud = 115200;
  cfg.rxPin = 9;
  cfg.txPin = 10;
  EXPECT(link.begin(cfg));
  EXPECT(fifo.byteTimeUs() == 86);
  EXPECT(!link.setPins(16, 17));
  link.onAck(onAck);

  const uint8_t payload[] = {0x34, 0x12};
  EXPECT(link.send(0x11, payload, 2, ROVER_ACK_REQUEST));
  bool saw = false;
  RoverFrame frame;
  for (int i = 0; i < 40; i++) {
    link.update();
    g_test_micros += fifo.byteTimeUs();
    fifo.update();
    if (link.read(frame)) {
      saw = true;
    }
  }
  EXPECT(saw);
  EXPECT(frame.type == 0x11);
  EXPECT(frame.ack == ROVER_ACK_REQUEST);
  EXPECT(frame.length == 2);
  EXPECT(frame.data[0] == 0x34);
  EXPECT(frame.data[1] == 0x12);
  EXPECT(g_acks == 1);

  RoverFifo faultFifo(32);
  RoverLink faulted(faultFifo);
  EXPECT(faulted.begin());
  RoverFaultConfig fault;
  fault.mode = ROVER_FAULT_CRC;
  fault.value = 0x00;
  faulted.setFaults(fault);
  EXPECT(faulted.send(0x22, payload, 2));
  bool crcError = false;
  bool delivered = false;
  for (int i = 0; i < 30; i++) {
    if (faulted.update() == ROVER_ERR_CRC) {
      crcError = true;
    }
    g_test_micros += faultFifo.byteTimeUs();
    faultFifo.update();
    if (faulted.read(frame)) {
      delivered = true;
    }
  }
  EXPECT(crcError);
  EXPECT(!delivered);
  EXPECT(faulted.faultStats().applied == 1);
}

void testTwoFifosTalk() {
  g_test_micros = 2000;
  g_acks = 0;
  RoverFifo toRight(32);
  RoverFifo toLeft(32);
  toRight.setPeer(toLeft);
  toLeft.setPeer(toRight);
  RoverLink left(toRight);
  RoverLink right(toLeft);
  EXPECT(left.begin());
  EXPECT(right.begin());
  left.onAck(onAck);

  const uint8_t speed[] = {0xE8, 0x03};
  EXPECT(left.send(0x11, speed, 2, ROVER_ACK_REQUEST));
  bool got = false;
  RoverFrame frame;
  for (int i = 0; i < 50; i++) {
    left.update();
    right.update();
    g_test_micros += toRight.byteTimeUs();
    toRight.update();
    toLeft.update();
    if (right.read(frame)) {
      got = true;
    }
  }
  EXPECT(got);
  EXPECT(frame.type == 0x11);
  EXPECT(frame.ack == ROVER_ACK_REQUEST);
  EXPECT(frame.length == 2);
  EXPECT(frame.data[0] == 0xE8);
  EXPECT(frame.data[1] == 0x03);
  EXPECT(g_acks == 1);
  EXPECT(!left.available());
}

void testEmptyReadLeavesFrameAlone() {
  MemorySerial serial;
  RoverLink link(serial);
  EXPECT(link.begin());
  RoverFrame frame;
  frame.type = 0x5A;
  EXPECT(!link.available());
  EXPECT(!link.read(frame));
  EXPECT(frame.type == 0x5A);
  EXPECT(link.update() == ROVER_OK);
}

}  // namespace

int main() {
  testConfigDefaults();
  testBeginOnMegaIgnoresPins();
  testKnownVectors();
  testPayloadCanContainStartByte();
  testRejectsBadFramesThenResyncs();
  testRejectsBadFramesInOneUpdate();
  testByteGap();
  testCustomGapAndRetries();
  testRetryThenAck();
  testGivesUpThenNextSendCanRetry();
  testMismatchedAckDoesNotFinishTheSend();
  testAckReplyGoesOutBeforeQueuedMessage();
  testSendValidation();
  testAvailableAbove255();
  testTwoBoards();
  testSecondFrameWaitsUntilTheFirstIsRead();
  testFaultsStayOffUntilAsked();
  testFaultCrcIsOneShotAndSkipsAckReplies();
  testFaultChangesTypeIdAndLengthOver();
  testFaultRateCountAndClear();
  testFaultRandomModesAndEmptyPayload();
  testFaultedFrameIsWhatGetsRetried();
  testFifoTimingAndDepth();
  testFifoLoopbackWithFault();
  testTwoFifosTalk();
  testEmptyReadLeavesFrameAlone();

  if (g_failures == 0) {
    printf("All RoverLink tests passed\n");
    return 0;
  }
  printf("%d assertion(s) failed\n", g_failures);
  return 1;
}
