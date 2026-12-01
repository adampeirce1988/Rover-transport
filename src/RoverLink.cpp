// RoverLink — framing, checksum, ack, and retry on one UART.
// Copyright (C) 2026 Adam Peirce. GPL-3.0. See LICENSE.
//
// The public calls are documented in RoverLink.h. This file is the
// byte state machine those calls share.

#include "RoverLink.h"

namespace {

// CRC-8, polynomial 0x07, initial value 0, not reflected, xor-out 0.
// Same routine the rover firmware uses. The leading 0xFF is not included.
uint8_t crc8(uint8_t crc, uint8_t data) {
  crc = static_cast<uint8_t>(crc ^ data);
  for (uint8_t bit = 0; bit < 8; bit++) {
    if ((crc & 0x80) != 0) {
      crc = static_cast<uint8_t>((crc << 1) ^ 0x07);
    } else {
      crc = static_cast<uint8_t>(crc << 1);
    }
  }
  return crc;
}

uint8_t crcOf(const RoverFrame& frame) {
  uint8_t crc = 0;
  crc = crc8(crc, frame.type);
  crc = crc8(crc, frame.ack);
  crc = crc8(crc, frame.id);
  crc = crc8(crc, frame.length);
  uint8_t count = frame.length;
  if (count > ROVER_MAX_DATA) {
    count = ROVER_MAX_DATA;
  }
  for (uint8_t i = 0; i < count; i++) {
    crc = crc8(crc, frame.data[i]);
  }
  return crc;
}

void clearFrame(RoverFrame& frame) {
  frame.type = 0;
  frame.ack = 0;
  frame.id = 0;
  frame.length = 0;
  for (uint8_t i = 0; i < ROVER_MAX_DATA; i++) {
    frame.data[i] = 0;
  }
  frame.crc = 0;
}

}  // namespace

RoverLink::RoverLink(HardwareSerial& port) : RoverLink(port, &port, nullptr) {}

RoverLink::RoverLink(RoverFifo& fifo) : RoverLink(fifo, nullptr, &fifo) {}

RoverLink::RoverLink(Stream& port, HardwareSerial* uart, RoverFifo* fifo)
    : port_(port),
      uart_(uart),
      fifo_(fifo),
      config_(),
      ackCallback_(nullptr),
      partial_(),
      received_(),
      outgoing_(),
      priority_(),
      pending_(),
      rxState_(RX_WAIT_START),
      payloadPos_(0),
      runningCrc_(0),
      nextId_(1),
      retryCount_(0),
      lastRxId_(0),
      ackType_(0),
      ackId_(0),
      lastByteUs_(0),
      ackStartUs_(0),
      started_(false),
      frameReady_(false),
      outgoingWaiting_(false),
      priorityWaiting_(false),
      ackWaiting_(false),
      ackSeen_(false),
      faultMode_(ROVER_FAULT_OFF),
      faultValue_(0),
      faultEvery_(1),
      faultCount_(0),
      faultRemaining_(0),
      faultSeen_(0),
      faultApplied_(0),
      faultRng_(0xA5A5A5A5UL) {}

bool RoverLink::begin() { return begin(config_); }

bool RoverLink::begin(const RoverLinkConfig& config) {
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
  // Refuse before touching the UART, so a bad pin cannot be pointed at flash.
  // A fifo has no pins, so this check does not apply to it.
  if (uart_ != nullptr && !roverEsp32PinsOk(config.rxPin, config.txPin)) {
    return false;
  }
#endif
  // On the Mega, rxPin and txPin are ignored. Serial1 stays on pins 18 and 19.
  config_ = config;
  openPort();
  started_ = true;
  return true;
}

void RoverLink::setBaud(uint32_t baud) {
  config_.baud = baud;
  if (started_) {
    openPort();
  }
}

bool RoverLink::setPins(int rxPin, int txPin) {
  if (uart_ == nullptr) {
    return false;
  }
  if (!roverEsp32PinsOk(rxPin, txPin)) {
    return false;
  }
  config_.rxPin = rxPin;
  config_.txPin = txPin;
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
  if (started_) {
    openPort();
  }
#endif
  return true;
}

void RoverLink::setRetries(uint8_t retries, uint16_t retryMs) {
  config_.retries = retries;
  config_.retryMs = retryMs;
}

void RoverLink::setByteGap(uint16_t byteGapMs) { config_.byteGapMs = byteGapMs; }

void RoverLink::onAck(void (*callback)()) { ackCallback_ = callback; }

void RoverLink::setFaults(const RoverFaultConfig& cfg) {
  if (cfg.mode == ROVER_FAULT_OFF || cfg.mode > ROVER_FAULT_DATA) {
    clearFaults();
    return;
  }
  faultMode_ = cfg.mode;
  faultValue_ = cfg.value;
  faultEvery_ = (cfg.every == 0) ? 1 : cfg.every;
  faultCount_ = cfg.count;
  faultRemaining_ = cfg.count;
  faultSeen_ = 0;
  faultApplied_ = 0;
}

void RoverLink::clearFaults() {
  faultMode_ = ROVER_FAULT_OFF;
  faultValue_ = 0;
  faultEvery_ = 1;
  faultCount_ = 0;
  faultRemaining_ = 0;
  faultSeen_ = 0;
  faultApplied_ = 0;
}

RoverFaultStats RoverLink::faultStats() const {
  RoverFaultStats stats;
  stats.active = (faultMode_ != ROVER_FAULT_OFF);
  stats.applied = faultApplied_;
  stats.remaining = stats.active ? faultRemaining_ : 0;
  return stats;
}

void RoverLink::setFaultSeed(uint32_t seed) {
  faultRng_ = (seed == 0) ? 0xA5A5A5A5UL : seed;
}

uint32_t RoverLink::faultRandom(uint32_t minInclusive, uint32_t maxExclusive) {
  if (maxExclusive <= minInclusive) {
    return minInclusive;
  }
  faultRng_ ^= faultRng_ << 13;
  faultRng_ ^= faultRng_ >> 17;
  faultRng_ ^= faultRng_ << 5;
  if (faultRng_ == 0) {
    faultRng_ = 0xA5A5A5A5UL;
  }
  const uint32_t span = maxExclusive - minInclusive;
  return minInclusive + (faultRng_ % span);
}

void RoverLink::applyFault(RoverFrame& frame) {
  if (faultSeen_ < 0xFFFF) {
    faultSeen_++;
  }
  const uint16_t every = (faultEvery_ == 0) ? 1 : faultEvery_;
  if ((faultSeen_ % every) != 0) {
    return;
  }

  switch (faultMode_) {
    case ROVER_FAULT_TYPE:
      frame.type = faultValue_;
      break;
    case ROVER_FAULT_ACK:
      frame.ack = faultValue_;
      break;
    case ROVER_FAULT_ID:
      frame.id = faultValue_;
      break;
    case ROVER_FAULT_LENGTH: {
      uint8_t next = static_cast<uint8_t>(faultRandom(0, ROVER_MAX_DATA + 1));
      if (next == frame.length) {
        next = (frame.length > 0) ? static_cast<uint8_t>(frame.length - 1) : 1;
      }
      frame.length = next;
      break;
    }
    case ROVER_FAULT_LENGTH_OVER:
      frame.length = static_cast<uint8_t>(ROVER_MAX_DATA + 1);
      break;
    case ROVER_FAULT_CRC_BIT: {
      const uint8_t bit = static_cast<uint8_t>(faultRandom(0, 8));
      frame.crc = static_cast<uint8_t>(frame.crc ^ (1U << bit));
      break;
    }
    case ROVER_FAULT_CRC:
      frame.crc = faultValue_;
      break;
    case ROVER_FAULT_DATA_BIT:
      if (frame.length > 0) {
        const uint8_t index = static_cast<uint8_t>(faultRandom(0, frame.length));
        const uint8_t bit = static_cast<uint8_t>(faultRandom(0, 8));
        frame.data[index] = static_cast<uint8_t>(frame.data[index] ^ (1U << bit));
      }
      break;
    case ROVER_FAULT_DATA:
      if (frame.length > 0) {
        const uint8_t index = static_cast<uint8_t>(faultRandom(0, frame.length));
        uint8_t value = static_cast<uint8_t>(faultRandom(0, 256));
        if (value == frame.data[index]) {
          value = static_cast<uint8_t>(value + 1);
        }
        frame.data[index] = value;
      }
      break;
    case ROVER_FAULT_OFF:
      break;
  }

  if (faultApplied_ < 0xFFFF) {
    faultApplied_++;
  }
  // count 0 stays armed. Any other count is the number of frames to change.
  if (faultCount_ != 0) {
    if (faultRemaining_ > 0) {
      faultRemaining_--;
    }
    if (faultRemaining_ == 0) {
      faultMode_ = ROVER_FAULT_OFF;
    }
  }
}

void RoverLink::openPort() {
  if (fifo_ != nullptr) {
    fifo_->begin(config_.baud);
    return;
  }
  if (uart_ == nullptr) {
    return;
  }
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
  uart_->begin(config_.baud, SERIAL_8N1, config_.rxPin, config_.txPin);
#else
  uart_->begin(config_.baud);
#endif
}

RoverFifo::RoverFifo(uint16_t capacity)
    : capacity_(capacity),
      txHead_(0),
      txTail_(0),
      rxHead_(0),
      rxTail_(0),
      byteUs_(0),
      lastMoveUs_(0),
      peer_(nullptr) {
  if (capacity_ < 2) {
    capacity_ = 2;
  }
  if (capacity_ > kMaxCapacity) {
    capacity_ = kMaxCapacity;
  }
  for (uint16_t i = 0; i < kMaxCapacity; i++) {
    tx_[i] = 0;
    rx_[i] = 0;
  }
}

uint16_t RoverFifo::next(uint16_t index) const {
  index++;
  if (index >= capacity_) {
    index = 0;
  }
  return index;
}

void RoverFifo::begin(uint32_t baud) {
  if (baud == 0) {
    baud = 1;
  }
  // 10 bits for 8N1. The old code added 0.5 after the integer division,
  // which does not change the result. 115200 baud -> 86 us.
  byteUs_ = (10UL * 1000000UL) / baud;
  if (byteUs_ == 0) {
    byteUs_ = 1;
  }
}

void RoverFifo::setPeer(RoverFifo& peer) { peer_ = (&peer == this) ? nullptr : &peer; }

void RoverFifo::clearPeer() { peer_ = nullptr; }

size_t RoverFifo::write(uint8_t byte) {
  if (next(txHead_) == txTail_) {
    return 0;
  }
  tx_[txHead_] = byte;
  txHead_ = next(txHead_);
  return 1;
}

int RoverFifo::available() {
  return static_cast<int>((rxHead_ + capacity_ - rxTail_) % capacity_);
}

int RoverFifo::peek() {
  if (rxTail_ == rxHead_) {
    return -1;
  }
  return rx_[rxTail_];
}

int RoverFifo::read() {
  if (rxTail_ == rxHead_) {
    return -1;
  }
  const uint8_t byte = rx_[rxTail_];
  rxTail_ = next(rxTail_);
  return byte;
}

void RoverFifo::update() {
  if (txHead_ == txTail_ || byteUs_ == 0) {
    return;
  }
  RoverFifo* dest = (peer_ != nullptr) ? peer_ : this;
  if (dest->next(dest->rxHead_) == dest->rxTail_) {
    return;
  }
  const uint32_t elapsed = micros() - lastMoveUs_;
  if (elapsed >= byteUs_) {
    dest->rx_[dest->rxHead_] = tx_[txTail_];
    lastMoveUs_ += byteUs_;
    dest->rxHead_ = dest->next(dest->rxHead_);
    txTail_ = next(txTail_);
  }
}

bool RoverLink::send(uint8_t type, const uint8_t* data, uint8_t length, uint8_t ack) {
  // The library already answers requests. This path is only for a sketch
  // that wants to send that answer itself.
  if (ack == ROVER_ACK_RESPONSE) {
    queueResponse(type, lastRxId_);
    return true;
  }
  if (ack > ROVER_ACK_NACK) {
    return false;
  }
  if (length > ROVER_MAX_DATA || (length > 0 && data == nullptr)) {
    return false;
  }
  if (outgoingWaiting_) {
    return false;
  }

  clearFrame(outgoing_);
  outgoing_.type = type;
  outgoing_.ack = ack;
  outgoing_.id = nextId_;
  outgoing_.length = length;
  for (uint8_t i = 0; i < length; i++) {
    outgoing_.data[i] = data[i];
  }
  outgoing_.crc = crcOf(outgoing_);
  // One compare when diagnostics are idle. The real checksum is already
  // stored, so changing a field makes the other board reject the frame.
  if (faultMode_ != ROVER_FAULT_OFF) {
    applyFault(outgoing_);
  }
  nextId_++;
  outgoingWaiting_ = true;
  return true;
}

void RoverLink::queueResponse(uint8_t type, uint8_t id) {
  clearFrame(priority_);
  priority_.type = type;
  priority_.ack = ROVER_ACK_RESPONSE;
  priority_.id = id;
  priority_.length = 0;
  priority_.crc = crcOf(priority_);
  priorityWaiting_ = true;
}

void RoverLink::writeFrame(const RoverFrame& frame) {
  // Never walk past data[] if a length ever got corrupted.
  uint8_t count = frame.length;
  if (count > ROVER_MAX_DATA) {
    count = ROVER_MAX_DATA;
  }
  port_.write(ROVER_START);
  port_.write(frame.type);
  port_.write(frame.ack);
  port_.write(frame.id);
  port_.write(frame.length);
  for (uint8_t i = 0; i < count; i++) {
    port_.write(frame.data[i]);
  }
  port_.write(frame.crc);
}

uint32_t RoverLink::nowUs() const { return micros(); }

bool RoverLink::gapExpired() const {
  // Unsigned subtraction still works when micros() wraps back to 0.
  const uint32_t limit = static_cast<uint32_t>(config_.byteGapMs) * 1000UL;
  return (nowUs() - lastByteUs_) > limit;
}

bool RoverLink::read(RoverFrame& frame) {
  if (!frameReady_) {
    return false;
  }
  frame = received_;
  frameReady_ = false;
  return true;
}

RoverLinkError RoverLink::update() {
  if (!started_) {
    return ROVER_OK;
  }
  RoverLinkError err = ROVER_OK;
  readIncoming(err);
  runTransmitter(err);
  return err;
}

void RoverLink::readIncoming(RoverLinkError& err) {
  // A partial frame dies when the next byte is too late. Check before
  // reading, so the late byte can still start a fresh frame.
  if (rxState_ != RX_WAIT_START && gapExpired()) {
    err = ROVER_ERR_GAP;
    rxState_ = RX_WAIT_START;
  }

  // Drain what the UART has already buffered. Those bytes arrived together,
  // so the 35 ms gap does not apply between them. Stop after one message
  // the sketch can read, and stop after 256 bytes so a stuck available()
  // cannot spin forever (256 is the ESP32 UART buffer).
  for (int n = 0; n < 256; n++) {
    if (frameReady_) {
      break;
    }
    if (port_.available() <= 0) {
      break;
    }
    const int value = port_.read();
    if (value < 0) {
      break;
    }
    lastByteUs_ = nowUs();
    takeByte(static_cast<uint8_t>(value), err);
  }
}

void RoverLink::takeByte(uint8_t byte, RoverLinkError& err) {
  switch (rxState_) {
    case RX_WAIT_START:
      if (byte == ROVER_START) {
        clearFrame(partial_);
        runningCrc_ = 0;
        payloadPos_ = 0;
        rxState_ = RX_TYPE;
      }
      break;

    case RX_TYPE:
      partial_.type = byte;
      runningCrc_ = crc8(runningCrc_, byte);
      rxState_ = RX_ACK;
      break;

    case RX_ACK:
      partial_.ack = byte;
      runningCrc_ = crc8(runningCrc_, byte);
      if (byte > ROVER_ACK_NACK) {
        err = ROVER_ERR_ACK;
        rxState_ = RX_WAIT_START;
      } else {
        rxState_ = RX_ID;
      }
      break;

    case RX_ID:
      partial_.id = byte;
      runningCrc_ = crc8(runningCrc_, byte);
      rxState_ = RX_LEN;
      break;

    case RX_LEN:
      if (byte > ROVER_MAX_DATA) {
        err = ROVER_ERR_LENGTH;
        rxState_ = RX_WAIT_START;
      } else {
        partial_.length = byte;
        runningCrc_ = crc8(runningCrc_, byte);
        payloadPos_ = 0;
        rxState_ = (byte == 0) ? RX_CRC : RX_DATA;
      }
      break;

    case RX_DATA:
      partial_.data[payloadPos_] = byte;
      runningCrc_ = crc8(runningCrc_, byte);
      payloadPos_++;
      if (payloadPos_ >= partial_.length) {
        rxState_ = RX_CRC;
      }
      break;

    case RX_CRC:
      partial_.crc = byte;
      if (byte != runningCrc_) {
        err = ROVER_ERR_CRC;
        rxState_ = RX_WAIT_START;
        break;
      }
      lastRxId_ = partial_.id;
      if (partial_.ack == ROVER_ACK_RESPONSE) {
        // A confirmation is not a message for the sketch. It closes a send.
        ackSeen_ = true;
        ackType_ = partial_.type;
        ackId_ = partial_.id;
      } else {
        received_ = partial_;
        frameReady_ = true;
        if (partial_.ack == ROVER_ACK_REQUEST) {
          // Reply first, ahead of anything the sketch queued.
          queueResponse(partial_.type, partial_.id);
        }
      }
      rxState_ = RX_WAIT_START;
      break;
  }
}

void RoverLink::runTransmitter(RoverLinkError& err) {
  // Accept a confirmation before starting another send, so it applies to
  // the frame already on the wire and not to one we are about to write.
  if (ackSeen_) {
    const bool match = ackWaiting_ && pending_.type == ackType_ && pending_.id == ackId_;
    ackSeen_ = false;
    if (match) {
      ackWaiting_ = false;
      if (ackCallback_ != nullptr) {
        ackCallback_();
      }
    }
  }

  const uint32_t retryLimit = static_cast<uint32_t>(config_.retryMs) * 1000UL;
  const bool retryDue = ackWaiting_ && (nowUs() - ackStartUs_) > retryLimit;

  // One frame per update(), in this order: reply to a request, resend
  // something that was not confirmed, then the message the sketch queued.
  if (priorityWaiting_) {
    writeFrame(priority_);
    priorityWaiting_ = false;
  } else if (retryDue) {
    if (retryCount_ < config_.retries) {
      writeFrame(pending_);
      retryCount_++;
      ackStartUs_ = nowUs();
    } else {
      ackWaiting_ = false;
      err = ROVER_ERR_NO_ACK;
    }
  } else if (outgoingWaiting_) {
    writeFrame(outgoing_);
    outgoingWaiting_ = false;
    if (outgoing_.ack == ROVER_ACK_REQUEST) {
      pending_ = outgoing_;
      ackWaiting_ = true;
      retryCount_ = 0;
      ackStartUs_ = nowUs();
    }
  }
}
