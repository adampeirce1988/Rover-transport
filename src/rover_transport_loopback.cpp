#include "rover_transport_loopback.h"

#include "rover_transport_config.h"

namespace rover {

TimedLoopback::TimedLoopback(uint16_t capacity, MicrosFn now_us)
    : capacity_(capacity),
      tx_head_(0),
      tx_tail_(0),
      rx_head_(0),
      rx_tail_(0),
      byte_us_(0),
      last_update_us_(0),
      now_us_(now_us) {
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

uint16_t TimedLoopback::next(uint16_t index) const {
  index++;
  if (index >= capacity_) {
    index = 0;
  }
  return index;
}

void TimedLoopback::begin(uint32_t baud) {
  if (baud == 0) {
    baud = 1;
  }
  byte_us_ = (static_cast<uint32_t>(LOOPBACK_BITS_PER_BYTE) * 1000000UL) / baud;
  if (byte_us_ == 0) {
    byte_us_ = 1;
  }
}

void TimedLoopback::writeByte(uint8_t byte) {
  if (next(tx_head_) == tx_tail_) {
    return;
  }
  tx_[tx_head_] = byte;
  tx_head_ = next(tx_head_);
}

int TimedLoopback::available() {
  return static_cast<int>((rx_head_ + capacity_ - rx_tail_) % capacity_);
}

int TimedLoopback::readByte() {
  if (rx_tail_ == rx_head_) {
    return -1;
  }
  const uint8_t byte = rx_[rx_tail_];
  rx_tail_ = next(rx_tail_);
  return byte;
}

void TimedLoopback::update() {
  if (tx_head_ == tx_tail_ || now_us_ == 0) {
    return;
  }
  if (next(rx_head_) == rx_tail_) {
    return;
  }
  const uint32_t elapsed = now_us_() - last_update_us_;
  if (elapsed >= byte_us_) {
    rx_[rx_head_] = tx_[tx_tail_];
    last_update_us_ += byte_us_;
    rx_head_ = next(rx_head_);
    tx_tail_ = next(tx_tail_);
  }
}

}  // namespace rover
