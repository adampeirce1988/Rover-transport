// RoverLink — one UART link between an ESP32 and an Arduino Mega 2560.
// Copyright (C) 2026 Adam Peirce. GPL-3.0. See LICENSE.
//
// This file and RoverLink.cpp are the whole library. They need only
// Arduino.h. The port is a HardwareSerial, which is Arduino's UART Stream.
//
// Quick start (same sketch shape on both boards):
//
//   RoverLink rover(Serial1);
//
//   void setup() {
//     Serial.begin(115200);   // USB / debug console
//     rover.begin();          // Serial1 at 250000 baud
//   }
//
//   void loop() {
//     rover.update();         // read the UART, send, retry, answer acks
//     RoverFrame frame;
//     if (rover.read(frame)) {
//       // frame.type, frame.data[0 .. frame.length)
//     }
//     rover.send(0xF3, payload, 2);  // when you have something to say
//   }
//
// Call the object whatever you like. On the ESP32, do not name it link:
// that core already has a function called link(), and the sketch will not
// compile.
//
// Call update() on every pass through loop(). Bytes wait in the UART buffer
// until you do. The Mega buffer is 64 bytes, which is only a few milliseconds
// at 250000 baud, so avoid long delays between updates.
//
// Wire frame (every field is one byte, written one at a time):
//
//   0xFF | TYPE | ACK | ID | LENGTH | DATA (0..6 bytes) | CRC-8
//
// ACK is 0 normal, 1 "please confirm", 2 "I got it", 3 NACK.
// CRC-8 covers TYPE through DATA (not the leading 0xFF). Polynomial 0x07,
// start value 0. A DATA byte may itself be 0xFF; LENGTH says where the
// frame ends. These are the same bytes the rover firmware already uses.

#ifndef ROVER_LINK_H
#define ROVER_LINK_H

#include <Arduino.h>

// Payload cannot be longer than this. Split bigger messages yourself.
static const uint8_t ROVER_MAX_DATA = 6;

// First byte of every frame.
static const uint8_t ROVER_START = 0xFF;

// Values of the ACK byte on the wire.
enum RoverAck : uint8_t {
  ROVER_ACK_NORMAL = 0,    // no confirmation asked for
  ROVER_ACK_REQUEST = 1,   // please send an ack
  ROVER_ACK_RESPONSE = 2,  // the confirmation; the library sends this for you
  ROVER_ACK_NACK = 3       // the other side refused the frame
};

// Diagnostic faults. The numbers match the old TX_FAULT_MODE values, so a
// diag command can keep sending the same integer it used to.
// Off until setFaults(). The checksum is filled in first, then the chosen
// field is changed, so the other board normally rejects the frame.
enum RoverFault : uint8_t {
  ROVER_FAULT_OFF = 0,
  ROVER_FAULT_TYPE = 1,         // type byte becomes value
  ROVER_FAULT_ACK = 2,          // ack byte becomes value
  ROVER_FAULT_ID = 3,           // id byte becomes value (the ack then misses)
  ROVER_FAULT_LENGTH = 4,       // length becomes some other value, 0..6
  ROVER_FAULT_LENGTH_OVER = 5,  // length byte becomes 7
  ROVER_FAULT_CRC_BIT = 6,      // flip one bit of the CRC
  ROVER_FAULT_CRC = 7,          // CRC byte becomes value
  ROVER_FAULT_DATA_BIT = 8,     // flip one bit in the payload
  ROVER_FAULT_DATA = 9          // replace one payload byte
};

// How setFaults() should mis-send. Defaults arm nothing.
// count 1 is the old one-shot injector. count 0 stays on until clearFaults().
// every N corrupts each Nth send() (the self-test used to count this itself).
struct RoverFaultConfig {
  RoverFault mode = ROVER_FAULT_OFF;
  uint8_t value = 0;
  uint16_t every = 1;
  uint16_t count = 1;
};

// What the injector has done since the last setFaults() or clearFaults().
// remaining is 0 while active when count was 0 ("until clear").
struct RoverFaultStats {
  bool active;
  uint16_t applied;
  uint16_t remaining;
};

// Why update() dropped something, or why a confirmed send gave up.
enum RoverLinkError : uint8_t {
  ROVER_OK = 0,
  ROVER_ERR_CRC,      // checksum did not match; frame dropped
  ROVER_ERR_GAP,      // too long between bytes; frame dropped
  ROVER_ERR_LENGTH,   // length byte was over 6; frame dropped
  ROVER_ERR_ACK,      // ack byte was not 0, 1, 2, or 3; frame dropped
  ROVER_ERR_NO_ACK    // retries ran out waiting for a confirmation
};

// One received or sent message. crc is the byte from the wire (already
// checked on receive). Bytes past data[length] are zero.
struct RoverFrame {
  uint8_t type;
  uint8_t ack;
  uint8_t id;
  uint8_t length;
  uint8_t data[ROVER_MAX_DATA];
  uint8_t crc;
};

// Every setting lives here. A sketch that is happy with the defaults never
// has to fill one in: rover.begin() uses these values.
//
//   RoverLinkConfig cfg;       // starts as the defaults below
//   cfg.baud = 115200;         // older rover firmware used 115200
//   rover.begin(cfg);
//
// On the Mega, rxPin and txPin are saved but not used. Serial1 is fixed
// at TX pin 18 and RX pin 19. On the ESP32 they choose the UART1 pads.
struct RoverLinkConfig {
  uint32_t baud = 250000;  // both boards must match
  int rxPin = 26;          // ESP32 RX. Mega ignores this.
  int txPin = 27;          // ESP32 TX. Mega ignores this.
  uint8_t retries = 3;     // extra sends after the first if no ack arrives
  uint16_t retryMs = 65;   // wait this long for an ack before sending again
  uint16_t byteGapMs = 35; // drop a partial frame if the next byte is later
};

// ESP32 pads wired to the flash chip. Never use these as RX or TX.
constexpr bool roverEsp32PinOk(int pin) {
  return pin >= 0 && !(pin >= 6 && pin <= 11);
}

// GPIO34-39 can listen (legal RX) but cannot drive a pin (illegal TX).
constexpr bool roverEsp32TxOk(int pin) {
  return roverEsp32PinOk(pin) && !(pin >= 34 && pin <= 39);
}

constexpr bool roverEsp32PinsOk(int rxPin, int txPin) {
  return roverEsp32PinOk(rxPin) && roverEsp32TxOk(txPin);
}

// The defaults above have to stay on legal ESP32 pads.
static_assert(roverEsp32PinsOk(26, 27), "Default ESP32 pins GPIO26/GPIO27 must stay legal");

// In-memory UART. Same behaviour as the old software FIFO: one byte moves
// from the transmit ring to the receive ring on each update(), after the
// 8N1 byte time at the baud you pass to begin(). One slot is left empty.
// Depth is 128 on the ESP32 and 64 on the Mega, unless you pass another size.
// With no peer, transmitted bytes come back to this same fifo (loopback).
// setPeer() aims them at another fifo so two links can talk with no wires.
// A sketch that never constructs one pays nothing for it.
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
static const uint16_t ROVER_FIFO_DEFAULT = 128;
#else
static const uint16_t ROVER_FIFO_DEFAULT = 64;
#endif

class RoverFifo : public Stream {
 public:
  static const uint16_t kMaxCapacity = 128;

  explicit RoverFifo(uint16_t capacity = ROVER_FIFO_DEFAULT);

  // Sets how long one byte takes. 115200 baud is 86 us. baud 0 is treated as 1.
  void begin(uint32_t baud);
  // Move at most one queued byte. Call once per loop(), after rover.update().
  void update();

  // Deliver transmitted bytes to peer instead of looping them back here.
  void setPeer(RoverFifo& peer);
  void clearPeer();

  uint32_t byteTimeUs() const { return byteUs_; }
  uint16_t capacity() const { return capacity_; }

  int available() override;
  int read() override;
  int peek() override;
  size_t write(uint8_t byte) override;
  void flush() override {}

 private:
  uint16_t next(uint16_t index) const;

  uint8_t tx_[kMaxCapacity];
  uint8_t rx_[kMaxCapacity];
  uint16_t capacity_;
  uint16_t txHead_;
  uint16_t txTail_;
  uint16_t rxHead_;
  uint16_t rxTail_;
  uint32_t byteUs_;
  uint32_t lastMoveUs_;
  RoverFifo* peer_;
};

// One link on one UART.
//
//   RoverLink rover(Serial1);   // not "link" — that name clashes on the ESP32
//   rover.begin();
//   rover.send(type, data, length);
//   rover.update();              // inside loop()
//   if (rover.available()) { rover.read(frame); }
class RoverLink {
 public:
  explicit RoverLink(HardwareSerial& port);
  // Same link, but bytes stay in fifo instead of a UART. begin() sets the
  // fifo's byte time from the baud and does not touch pins.
  explicit RoverLink(RoverFifo& fifo);

  // Open the port. Uses the config already stored (the defaults, unless a
  // setter changed them). On an ESP32 UART, returns false and leaves the
  // UART untouched when a pin is negative, in GPIO6-11, or TX is GPIO34-39.
  // On the Mega, pins are ignored and this opens Serial1 at config.baud.
  // On a RoverFifo, pins are ignored and this only sets the byte time.
  bool begin();
  bool begin(const RoverLinkConfig& config);

  // Change one setting. Baud and pins take effect immediately if begin()
  // has already succeeded; otherwise they wait for begin(). setPins()
  // returns false for a pin the ESP32 cannot use, and does not change the
  // running UART in that case. The Mega cannot remap Serial1, so a legal
  // setPins() is only stored.
  void setBaud(uint32_t baud);
  bool setPins(int rxPin, int txPin);
  void setRetries(uint8_t retries, uint16_t retryMs);
  void setByteGap(uint16_t byteGapMs);

  const RoverLinkConfig& config() const { return config_; }

  // Queue one message. length 0 may pass a null data pointer.
  // Returns false if length is over 6, data is null while length > 0,
  // ack is not one of the four RoverAck values, or a message is already
  // waiting to go out (call update() so it can send, then try again).
  //
  // ack defaults to ROVER_ACK_NORMAL. Pass ROVER_ACK_REQUEST to ask the
  // other board to confirm; this link then retries on its own.
  // ROVER_ACK_RESPONSE is answered automatically when a request arrives,
  // so sketches do not need to send it. Passing it queues that answer
  // for the last received id and ignores data.
  //
  // Each accepted send gets the next id, starting at 1.
  bool send(uint8_t type, const uint8_t* data = nullptr, uint8_t length = 0,
            uint8_t ack = ROVER_ACK_NORMAL);

  // Runs when the other board confirms a ROVER_ACK_REQUEST.
  // Keep it short, and do not call update() from it.
  void onAck(void (*callback)());

  // Optional diagnostics, compiled in on both boards and idle until used.
  // send() checks one flag; with the fault off that is the whole cost.
  // Corrupts frames you queue. Automatic ack replies are not touched.
  // A USB diag line can call these. See the README for an example.
  void setFaults(const RoverFaultConfig& cfg);
  void clearFaults();
  RoverFaultStats faultStats() const;
  // Restarts the random choices used by the LENGTH, CRC_BIT, and DATA modes.
  // seed 0 selects the built-in starting value.
  void setFaultSeed(uint32_t seed);

  // Call from loop(). Reads whatever the UART has buffered, writes at most
  // one outgoing frame (an ack reply, then a retry, then your message),
  // and returns the latest problem seen on this call.
  RoverLinkError update();

  // One finished frame is held until read(). update() leaves any further
  // bytes in the UART until you read(), so the next frame cannot overwrite
  // this one. Ack replies (ACK = 2) are not reported here; they complete a
  // send and run onAck instead.
  bool available() const { return frameReady_; }
  bool read(RoverFrame& frame);

 private:
  // Bytes of a frame, after the leading 0xFF.
  enum RxState : uint8_t {
    RX_WAIT_START = 0,
    RX_TYPE,
    RX_ACK,
    RX_ID,
    RX_LEN,
    RX_DATA,
    RX_CRC
  };

  RoverLink(Stream& port, HardwareSerial* uart, RoverFifo* fifo);

  void openPort();
  void queueResponse(uint8_t type, uint8_t id);
  void applyFault(RoverFrame& frame);
  uint32_t faultRandom(uint32_t minInclusive, uint32_t maxExclusive);
  void writeFrame(const RoverFrame& frame);
  void readIncoming(RoverLinkError& err);
  void takeByte(uint8_t byte, RoverLinkError& err);
  void runTransmitter(RoverLinkError& err);
  bool gapExpired() const;
  uint32_t nowUs() const;

  Stream& port_;
  HardwareSerial* uart_;
  RoverFifo* fifo_;
  RoverLinkConfig config_;
  void (*ackCallback_)();

  RoverFrame partial_;
  RoverFrame received_;
  RoverFrame outgoing_;
  RoverFrame priority_;
  RoverFrame pending_;

  RxState rxState_;
  uint8_t payloadPos_;
  uint8_t runningCrc_;
  uint8_t nextId_;
  uint8_t retryCount_;
  uint8_t lastRxId_;
  uint8_t ackType_;
  uint8_t ackId_;

  uint32_t lastByteUs_;
  uint32_t ackStartUs_;

  bool started_;
  bool frameReady_;
  bool outgoingWaiting_;
  bool priorityWaiting_;
  bool ackWaiting_;
  bool ackSeen_;

  RoverFault faultMode_;
  uint8_t faultValue_;
  uint16_t faultEvery_;
  uint16_t faultCount_;
  uint16_t faultRemaining_;
  uint16_t faultSeen_;
  uint16_t faultApplied_;
  uint32_t faultRng_;
};

#endif
