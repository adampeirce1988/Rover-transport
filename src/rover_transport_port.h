#ifndef ROVER_TRANSPORT_PORT_H
#define ROVER_TRANSPORT_PORT_H

#include <stdint.h>

namespace rover {

// Byte pipe used by the link. HardwareSerial, the software loopback, and
// host tests all sit behind this. available() is an int so a full ESP32
// UART buffer (256 bytes or more) is not reported as empty the way the
// original uint8_t function pointer did.
class IBytePort {
 public:
  virtual ~IBytePort() {}
  virtual void writeByte(uint8_t byte) = 0;
  virtual int available() = 0;
  // -1 when empty, otherwise 0..255.
  virtual int readByte() = 0;
};

typedef uint32_t (*MicrosFn)();
typedef uint32_t (*RandomFn)(uint32_t min_inclusive, uint32_t max_exclusive);

}  // namespace rover

#if defined(ARDUINO)

#include <Arduino.h>

namespace rover {

class ArduinoStreamPort : public IBytePort {
 public:
  ArduinoStreamPort() : stream_(0) {}
  explicit ArduinoStreamPort(Stream& stream) : stream_(&stream) {}

  void bind(Stream& stream) { stream_ = &stream; }
  bool bound() const { return stream_ != 0; }

  void writeByte(uint8_t byte) {
    if (stream_ != 0) {
      stream_->write(byte);
    }
  }

  int available() {
    if (stream_ == 0) {
      return 0;
    }
    return stream_->available();
  }

  int readByte() {
    if (stream_ == 0) {
      return -1;
    }
    return stream_->read();
  }

 private:
  Stream* stream_;
};

}  // namespace rover

#endif  // ARDUINO

#endif
