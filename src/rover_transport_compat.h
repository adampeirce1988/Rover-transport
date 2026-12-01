#ifndef ROVER_TRANSPORT_COMPAT_H
#define ROVER_TRANSPORT_COMPAT_H

// Drop-in names from tracked_rover lib/transport_layer/transport.h.
// Include the project global_config.h first when it #defines COMS_PORT,
// then call the same transport_init / update_rx_fsm / update_tx_fsm sequence.

#include "rover_transport.h"

using rover::RX_RETURN_CODES;
using rover::TX_RETURN_CODES;
using rover::TX_FAULT_MODE;
namespace TRANSPORT_ACK_TYPE = rover::TRANSPORT_ACK_TYPE;

typedef rover::Frame frame;

#if defined(ARDUINO)

bool transport_bind_serial(HardwareSerial& port);

// Begins the bound serial port and the software loopback at baud_rate.
// When COMS_PORT is visible, transport_init binds that port first.
bool transport_start(uint32_t baud_rate);

inline bool transport_init(uint32_t baud_rate) {
#if defined(COMS_PORT)
  transport_bind_serial(COMS_PORT);
#endif
  return transport_start(baud_rate);
}

bool transport_set_fifo();
bool transport_set_uart();
bool transport_set_default();
void fifo_io_uart_engine_update();

void transport_on_ack_validated(void (*callback)());

void transport_queue_message(uint8_t type, uint8_t ack, uint8_t dlc, uint8_t* data);
void transport_get_frame(frame* out);
bool frame_available();

void set_tx_fault_injection_active(TX_FAULT_MODE type, uint8_t value);
uint16_t transport_get_tx_latency();
uint16_t transport_get_rx_latency();

RX_RETURN_CODES update_rx_fsm();
TX_RETURN_CODES update_tx_fsm();

#endif  // ARDUINO

#endif
