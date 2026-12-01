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
  testEmptyReadLeavesFrameAlone();

  if (g_failures == 0) {
    printf("All RoverLink tests passed\n");
    return 0;
  }
  printf("%d assertion(s) failed\n", g_failures);
  return 1;
}
