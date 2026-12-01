#include "rover_transport_compat.h"

#if defined(ARDUINO)

namespace {

uint32_t compatMicros() { return static_cast<uint32_t>(micros()); }

uint32_t compatRandom(uint32_t min_inclusive, uint32_t max_exclusive) {
  return static_cast<uint32_t>(random(min_inclusive, max_exclusive));
}

rover::ArduinoStreamPort g_uart;
rover::TimedLoopback g_fifo(rover::LOOPBACK_CAPACITY, compatMicros);
rover::TransportLink g_link(g_uart, compatMicros);
HardwareSerial* g_serial = 0;
bool g_fifo_selected = false;

}  // namespace

bool transport_bind_serial(HardwareSerial& port) {
  g_serial = &port;
  g_uart.bind(port);
  return true;
}

bool transport_start(uint32_t baud_rate) {
  g_link.setRandomSource(compatRandom);
  g_fifo.begin(baud_rate);
  if (g_serial == 0) {
    return false;
  }
#if defined(ESP32) || defined(ARDUINO_ARCH_ESP32)
  // Explicit pads. begin(baud) alone would follow the core's UART1 default.
  return rover_transport_begin(*g_serial, baud_rate);
#else
  g_serial->begin(baud_rate);
  return true;
#endif
}

bool transport_set_fifo() {
  g_link.bind(g_fifo);
  g_fifo_selected = true;
  return true;
}

bool transport_set_uart() {
  g_link.bind(g_uart);
  g_fifo_selected = false;
  return g_uart.bound();
}

bool transport_set_default() { return transport_set_uart(); }

void fifo_io_uart_engine_update() {
  if (g_fifo_selected) {
    g_fifo.update();
  }
}

void transport_on_ack_validated(void (*callback)()) { g_link.onAckValidated(callback); }

void transport_queue_message(uint8_t type, uint8_t ack, uint8_t dlc, uint8_t* data) {
  g_link.queueMessage(type, ack, dlc, data);
}

void transport_get_frame(frame* out) {
  if (out == 0) {
    return;
  }
  g_link.copyRxFrame(*out);
}

bool frame_available() { return g_link.frameAvailable(); }

void set_tx_fault_injection_active(TX_FAULT_MODE type, uint8_t value) {
  g_link.setTxFault(type, value);
}

uint16_t transport_get_tx_latency() { return g_link.txLatency(); }

uint16_t transport_get_rx_latency() { return g_link.rxLatency(); }

RX_RETURN_CODES update_rx_fsm() { return g_link.updateRx(); }

TX_RETURN_CODES update_tx_fsm() { return g_link.updateTx(); }

#endif  // ARDUINO
