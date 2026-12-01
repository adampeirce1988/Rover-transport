#ifndef ROVER_TRANSPORT_LINK_H
#define ROVER_TRANSPORT_LINK_H

#include <stdint.h>

#include "rover_transport_port.h"
#include "rover_transport_types.h"

namespace rover {

// Byte-oriented transport used by both boards.
//
// Call updateRx() then updateTx() once per main-loop pass, in that order.
// updateRx() consumes at most one byte. At 115200 baud a byte arrives about
// every 87 us, so the loop has to keep up or the UART hardware buffer fills.
//
// An ACK request is answered automatically with a priority frame
// (same TYPE and ID, ACK = 0x02, DLC = 0). That response is not delivered
// to the application. Normal frames and NACKs are.
class TransportLink {
 public:
  TransportLink(IBytePort& port, MicrosFn now_us);

  void bind(IBytePort& port);
  void onAckValidated(void (*callback)());
  void setRandomSource(RandomFn random_fn);

  // ACK_RESPONSE ignores id, dlc, and data and answers the last RX id,
  // matching transport_queue_message. Other ack values are sent as queued.
  // Returns false when DLC is illegal or the payload pointer is null.
  bool queueMessage(uint8_t type, uint8_t ack, uint8_t dlc, const uint8_t* data);

  bool frameAvailable() const;
  // Copies the completed frame and clears the ready flag.
  // Returns false, and leaves out unchanged, when nothing is waiting.
  bool getFrame(Frame& out);
  // Always copies the RX struct and clears the ready flag.
  void copyRxFrame(Frame& out);

  RX_RETURN_CODES updateRx();
  TX_RETURN_CODES updateTx();

  uint16_t txLatency() const;
  uint16_t rxLatency() const;
  uint8_t packetId() const;

  // Next successfully packed data frame is corrupted once, then the fault
  // disarms. ACK responses are not faulted. Same modes as the rover self-test.
  void setTxFault(TX_FAULT_MODE mode, uint8_t value);

 private:
  enum TxState {
    TX_STATE_IDLE = 0,
    TX_STATE_SENDING,
    TX_STATE_RETRY,
    TX_STATE_SUCCESS,
    TX_STATE_FAILED
  };

  enum RxState {
    RX_STATE_WAIT_START = 0,
    RX_STATE_READ_TYPE,
    RX_STATE_READ_ACK,
    RX_STATE_READ_ID,
    RX_STATE_READ_DLC,
    RX_STATE_READ_PAYLOAD,
    RX_STATE_READ_CRC,
    RX_STATE_ERROR
  };

  struct TxSlot {
    Frame frame;
    bool waiting;
    TX_RETURN_CODES error;
  };

  struct PendingAck {
    Frame frame;
    bool waiting;
    bool retry;
    bool failed;
    uint32_t ack_timestamp;
    uint8_t retry_counter;
    TX_RETURN_CODES error;
  };

  struct RxSlot {
    Frame frame;
    uint8_t crc_check;
    uint8_t payload_position;
    bool frame_ready;
    RX_RETURN_CODES error;
  };

  struct RxAck {
    uint8_t type;
    uint8_t id;
    bool valid;
  };

  bool packMessage(uint8_t type, uint8_t ack, uint8_t id, uint8_t dlc,
                   const uint8_t* data, Frame& frame);
  void packAck(uint8_t type, uint8_t id, Frame& frame);
  void applyFault(Frame& frame);
  void transmit(const Frame& frame);
  void resetRx();
  void clearRxAck();
  bool rxWatchdogExpired() const;
  uint32_t now() const;
  uint32_t randomBetween(uint32_t min_inclusive, uint32_t max_exclusive);

  IBytePort* port_;
  MicrosFn now_us_;
  void (*ack_callback_)();
  RandomFn random_;
  uint32_t rng_state_;

  TxSlot priority_;
  TxSlot normal_;
  PendingAck pending_;
  RxSlot rx_;
  RxAck rx_ack_;
  const Frame* active_;

  TxState tx_state_;
  RxState rx_state_;
  uint8_t packet_id_;

  uint32_t tx_start_us_;
  uint32_t rx_start_us_;
  uint32_t tx_elapsed_us_;
  uint32_t rx_elapsed_us_;
  uint32_t last_byte_us_;

  bool fault_armed_;
  TX_FAULT_MODE fault_mode_;
  uint8_t fault_value_;
};

}  // namespace rover

#endif
