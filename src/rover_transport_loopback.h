#ifndef ROVER_TRANSPORT_LOOPBACK_H
#define ROVER_TRANSPORT_LOOPBACK_H

#include <stdint.h>

#include "rover_transport_port.h"

namespace rover {

// Baud-timed loop of TX bytes back into RX. This is the FIFO self-test
// engine from transport_fifo.cpp: one byte moves per update() after the
// 8N1 byte time has elapsed. One slot stays empty so head == tail means empty.
class TimedLoopback : public IBytePort {
 public:
  static const uint16_t kMaxCapacity = 128;

  TimedLoopback(uint16_t capacity, MicrosFn now_us);

  void begin(uint32_t baud);
  void update();

  void writeByte(uint8_t byte);
  int available();
  int readByte();

  uint32_t byteTimeUs() const { return byte_us_; }
  uint16_t capacity() const { return capacity_; }

 private:
  uint16_t next(uint16_t index) const;

  uint8_t tx_[kMaxCapacity];
  uint8_t rx_[kMaxCapacity];
  uint16_t capacity_;
  uint16_t tx_head_;
  uint16_t tx_tail_;
  uint16_t rx_head_;
  uint16_t rx_tail_;
  uint32_t byte_us_;
  uint32_t last_update_us_;
  MicrosFn now_us_;
};

}  // namespace rover

#endif
