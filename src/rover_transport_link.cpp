#include "rover_transport_link.h"

#include "rover_transport_codec.h"

namespace rover {

namespace {

uint16_t saturateU16(uint32_t value) {
  if (value > 0xFFFFUL) {
    return 0xFFFF;
  }
  return static_cast<uint16_t>(value);
}

}  // namespace

TransportLink::TransportLink(IBytePort& port, MicrosFn now_us)
    : port_(&port),
      now_us_(now_us),
      ack_callback_(0),
      random_(0),
      rng_state_(0xA5A5A5A5UL),
      active_(0),
      tx_state_(TX_STATE_IDLE),
      rx_state_(RX_STATE_WAIT_START),
      packet_id_(0x01),
      tx_start_us_(0),
      rx_start_us_(0),
      tx_elapsed_us_(0),
      rx_elapsed_us_(0),
      last_byte_us_(0),
      fault_armed_(false),
      fault_mode_(TX_FAULT_MODE::NONE),
      fault_value_(0) {
  clearFrame(priority_.frame);
  priority_.waiting = false;
  priority_.error = TX_RETURN_CODES::TX_IDLE_STATE;

  clearFrame(normal_.frame);
  normal_.waiting = false;
  normal_.error = TX_RETURN_CODES::TX_IDLE_STATE;

  clearFrame(pending_.frame);
  pending_.waiting = false;
  pending_.retry = false;
  pending_.failed = false;
  pending_.ack_timestamp = 0;
  pending_.retry_counter = 0;
  pending_.error = TX_RETURN_CODES::UNINITIALIZED;

  resetRx();
  clearRxAck();
}

void TransportLink::bind(IBytePort& port) { port_ = &port; }

void TransportLink::onAckValidated(void (*callback)()) { ack_callback_ = callback; }

void TransportLink::setRandomSource(RandomFn random_fn) { random_ = random_fn; }

uint32_t TransportLink::now() const {
  if (now_us_ == 0) {
    return 0;
  }
  return now_us_();
}

uint32_t TransportLink::randomBetween(uint32_t min_inclusive, uint32_t max_exclusive) {
  if (max_exclusive <= min_inclusive) {
    return min_inclusive;
  }
  if (random_ != 0) {
    return random_(min_inclusive, max_exclusive);
  }
  rng_state_ ^= rng_state_ << 13;
  rng_state_ ^= rng_state_ >> 17;
  rng_state_ ^= rng_state_ << 5;
  if (rng_state_ == 0) {
    rng_state_ = 0xA5A5A5A5UL;
  }
  const uint32_t span = max_exclusive - min_inclusive;
  return min_inclusive + (rng_state_ % span);
}

bool TransportLink::queueMessage(uint8_t type, uint8_t ack, uint8_t dlc, const uint8_t* data) {
  if (ack == TRANSPORT_ACK_TYPE::ACK_RESPONSE) {
    packAck(type, rx_.frame.ID, priority_.frame);
    priority_.waiting = true;
    return true;
  }
  if (!packMessage(type, ack, packet_id_, dlc, data, normal_.frame)) {
    tx_state_ = TX_STATE_FAILED;
    return false;
  }
  normal_.waiting = true;
  return true;
}

bool TransportLink::packMessage(uint8_t type, uint8_t ack, uint8_t id, uint8_t dlc,
                                const uint8_t* data, Frame& frame) {
  if (dlc > MAX_PAYLOAD_LEN) {
    return false;
  }
  if (dlc > 0 && data == 0) {
    return false;
  }

  clearFrame(frame);
  frame.TYPE = type;
  frame.ACK = ack;
  frame.ID = id;
  frame.DLC = dlc;
  for (uint8_t i = 0; i < dlc; i++) {
    frame.payload[i] = data[i];
  }
  frame.CRC = crc8OfFrame(frame);
  applyFault(frame);
  return true;
}

void TransportLink::packAck(uint8_t type, uint8_t id, Frame& frame) {
  clearFrame(frame);
  frame.TYPE = type;
  frame.ACK = TRANSPORT_ACK_TYPE::ACK_RESPONSE;
  frame.ID = id;
  frame.DLC = 0;
  frame.CRC = crc8OfFrame(frame);
}

void TransportLink::setTxFault(TX_FAULT_MODE mode, uint8_t value) {
  fault_mode_ = mode;
  fault_value_ = value;
  fault_armed_ = true;
}

void TransportLink::applyFault(Frame& frame) {
  if (!fault_armed_) {
    return;
  }
  fault_armed_ = false;

  switch (fault_mode_) {
    case TX_FAULT_MODE::TYPE_CHANGE:
      frame.TYPE = fault_value_;
      break;
    case TX_FAULT_MODE::ACK_CHANGE:
      frame.ACK = fault_value_;
      break;
    case TX_FAULT_MODE::ID_CHANGE:
      frame.ID = fault_value_;
      break;
    case TX_FAULT_MODE::RAND_DLC_CHANGE: {
      uint8_t next_dlc = static_cast<uint8_t>(randomBetween(0, MAX_PAYLOAD_LEN + 1));
      if (next_dlc == frame.DLC) {
        if (frame.DLC > 0) {
          next_dlc = static_cast<uint8_t>(frame.DLC - 1);
        } else {
          next_dlc = 1;
        }
      }
      frame.DLC = next_dlc;
      break;
    }
    case TX_FAULT_MODE::DLC_OVER_MAX_CAPACITY:
      frame.DLC = static_cast<uint8_t>(MAX_PAYLOAD_LEN + 1);
      break;
    case TX_FAULT_MODE::CRC_RAND_FLIP_BIT: {
      const uint8_t bit = static_cast<uint8_t>(randomBetween(0, 8));
      frame.CRC = static_cast<uint8_t>(frame.CRC ^ (1U << bit));
      break;
    }
    case TX_FAULT_MODE::CRC_CHANGE:
      frame.CRC = fault_value_;
      break;
    case TX_FAULT_MODE::RAND_DATA_FLIP_BIT:
      if (frame.DLC > 0) {
        const uint8_t index = static_cast<uint8_t>(randomBetween(0, frame.DLC));
        const uint8_t bit = static_cast<uint8_t>(randomBetween(0, 8));
        frame.payload[index] = static_cast<uint8_t>(frame.payload[index] ^ (1U << bit));
      }
      break;
    case TX_FAULT_MODE::RAND_DATA_CHANGE:
      if (frame.DLC > 0) {
        const uint8_t index = static_cast<uint8_t>(randomBetween(0, frame.DLC));
        uint8_t value = static_cast<uint8_t>(randomBetween(0, 256));
        if (value == frame.payload[index]) {
          value = static_cast<uint8_t>(value + 1);
        }
        frame.payload[index] = value;
      }
      break;
    case TX_FAULT_MODE::NONE:
      break;
  }
}

void TransportLink::transmit(const Frame& frame) {
  if (port_ == 0) {
    return;
  }
  // DLC can be forced above the array by fault injection. Never read past it.
  uint8_t count = frame.DLC;
  if (count > MAX_PAYLOAD_LEN) {
    count = MAX_PAYLOAD_LEN;
  }
  port_->writeByte(START_BYTE);
  port_->writeByte(frame.TYPE);
  port_->writeByte(frame.ACK);
  port_->writeByte(frame.ID);
  port_->writeByte(frame.DLC);
  for (uint8_t i = 0; i < count; i++) {
    port_->writeByte(frame.payload[i]);
  }
  port_->writeByte(frame.CRC);
}

bool TransportLink::frameAvailable() const { return rx_.frame_ready; }

bool TransportLink::getFrame(Frame& out) {
  if (!rx_.frame_ready) {
    return false;
  }
  out = rx_.frame;
  rx_.frame_ready = false;
  return true;
}

void TransportLink::copyRxFrame(Frame& out) {
  out = rx_.frame;
  rx_.frame_ready = false;
}

void TransportLink::resetRx() {
  clearFrame(rx_.frame);
  rx_.crc_check = 0;
  rx_.payload_position = 0;
  rx_.frame_ready = false;
  rx_.error = RX_RETURN_CODES::UNINITIALIZED;
}

void TransportLink::clearRxAck() {
  rx_ack_.type = 0;
  rx_ack_.id = 0;
  rx_ack_.valid = false;
}

bool TransportLink::rxWatchdogExpired() const {
  if (rx_state_ == RX_STATE_WAIT_START) {
    return false;
  }
  return (now() - last_byte_us_) > MSG_WDT_TIMEOUT_US;
}

uint16_t TransportLink::txLatency() const { return saturateU16(tx_elapsed_us_); }

uint16_t TransportLink::rxLatency() const { return saturateU16(rx_elapsed_us_); }

uint8_t TransportLink::packetId() const { return packet_id_; }

RX_RETURN_CODES TransportLink::updateRx() {
  RX_RETURN_CODES status = RX_RETURN_CODES::UNINITIALIZED;
  const int available = (port_ == 0) ? 0 : port_->available();
  int incoming = -1;

  if (available > 0 || rx_state_ == RX_STATE_ERROR) {
    if (available > 0 && rx_state_ != RX_STATE_ERROR) {
      incoming = port_->readByte();
      if (incoming >= 0) {
        last_byte_us_ = now();
      }
    }

    if (incoming >= 0 || rx_state_ == RX_STATE_ERROR) {
      const uint8_t byte = (incoming < 0) ? 0 : static_cast<uint8_t>(incoming);

      switch (rx_state_) {
        case RX_STATE_WAIT_START:
          if (byte == START_BYTE) {
            rx_start_us_ = now();
            resetRx();
            rx_state_ = RX_STATE_READ_TYPE;
            status = RX_RETURN_CODES::START_RECEIVED;
          } else {
            status = RX_RETURN_CODES::WAITING_FOR_START;
          }
          break;

        case RX_STATE_READ_TYPE:
          rx_.frame.TYPE = byte;
          rx_.crc_check = crc8Update(rx_.crc_check, byte);
          rx_state_ = RX_STATE_READ_ACK;
          status = RX_RETURN_CODES::TYPE_RECEIVED;
          break;

        case RX_STATE_READ_ACK:
          rx_.frame.ACK = byte;
          rx_.crc_check = crc8Update(rx_.crc_check, byte);
          if (byte == TRANSPORT_ACK_TYPE::ACK_REQUEST ||
              byte == TRANSPORT_ACK_TYPE::ACK_RESPONSE ||
              byte == TRANSPORT_ACK_TYPE::NACK ||
              byte == TRANSPORT_ACK_TYPE::NORMAL_FRAME) {
            rx_state_ = RX_STATE_READ_ID;
            if (byte == TRANSPORT_ACK_TYPE::ACK_REQUEST) {
              status = RX_RETURN_CODES::ACK_REQUEST_RECEIVED;
            } else if (byte == TRANSPORT_ACK_TYPE::ACK_RESPONSE) {
              status = RX_RETURN_CODES::ACK_RESPONSE_RECEIVED;
            } else if (byte == TRANSPORT_ACK_TYPE::NACK) {
              status = RX_RETURN_CODES::NACK_REQUEST_RECEIVED;
            } else {
              status = RX_RETURN_CODES::NORMAL_FRAME_RECEIVED;
            }
          } else {
            rx_.error = RX_RETURN_CODES::ACK_OUT_OF_RANGE;
            status = RX_RETURN_CODES::ACK_OUT_OF_RANGE;
            rx_state_ = RX_STATE_ERROR;
          }
          break;

        case RX_STATE_READ_ID:
          rx_.frame.ID = byte;
          rx_.crc_check = crc8Update(rx_.crc_check, byte);
          rx_state_ = RX_STATE_READ_DLC;
          status = RX_RETURN_CODES::ID_RECEIVED;
          break;

        case RX_STATE_READ_DLC:
          if (byte > MAX_PAYLOAD_LEN) {
            status = RX_RETURN_CODES::DLC_OVER_CAPACITY;
            rx_.error = RX_RETURN_CODES::DLC_OVER_CAPACITY;
            rx_state_ = RX_STATE_ERROR;
          } else {
            rx_.frame.DLC = byte;
            rx_.crc_check = crc8Update(rx_.crc_check, byte);
            rx_state_ = (byte == 0) ? RX_STATE_READ_CRC : RX_STATE_READ_PAYLOAD;
            status = RX_RETURN_CODES::DLC_RECEIVED;
          }
          break;

        case RX_STATE_READ_PAYLOAD:
          if (rx_.payload_position < rx_.frame.DLC) {
            rx_.frame.payload[rx_.payload_position] = byte;
            rx_.crc_check = crc8Update(rx_.crc_check, byte);
            rx_.payload_position++;
            status = RX_RETURN_CODES::RECEIVING_DATA;
          }
          if (rx_.payload_position == rx_.frame.DLC) {
            rx_state_ = RX_STATE_READ_CRC;
            status = RX_RETURN_CODES::PAYLOAD_COMPLETE;
          } else if (rx_.payload_position > rx_.frame.DLC) {
            rx_state_ = RX_STATE_ERROR;
            status = RX_RETURN_CODES::PAYLOAD_OVERFLOW;
            rx_.error = RX_RETURN_CODES::PAYLOAD_OVERFLOW;
          }
          break;

        case RX_STATE_READ_CRC:
          rx_.frame.CRC = byte;
          if (rx_.crc_check != rx_.frame.CRC) {
            status = RX_RETURN_CODES::CRC_ERROR;
            rx_.error = RX_RETURN_CODES::CRC_ERROR;
            rx_state_ = RX_STATE_ERROR;
            break;
          }
          if (rx_.frame.ACK == TRANSPORT_ACK_TYPE::ACK_REQUEST) {
            packAck(rx_.frame.TYPE, rx_.frame.ID, priority_.frame);
            priority_.waiting = true;
            rx_.frame_ready = true;
            status = RX_RETURN_CODES::FRAME_READY;
          } else if (rx_.frame.ACK == TRANSPORT_ACK_TYPE::ACK_RESPONSE) {
            rx_ack_.type = rx_.frame.TYPE;
            rx_ack_.id = rx_.frame.ID;
            rx_ack_.valid = true;
            status = RX_RETURN_CODES::ACK_READY;
          } else {
            rx_.frame_ready = true;
            status = RX_RETURN_CODES::FRAME_READY;
          }
          rx_elapsed_us_ = now() - rx_start_us_;
          rx_state_ = RX_STATE_WAIT_START;
          break;

        case RX_STATE_ERROR:
          resetRx();
          rx_state_ = RX_STATE_WAIT_START;
          break;
      }
    }
  }

  if (rxWatchdogExpired() && rx_state_ != RX_STATE_WAIT_START) {
    status = RX_RETURN_CODES::MSG_TIMEOUT_ERROR;
    rx_.error = RX_RETURN_CODES::MSG_TIMEOUT_ERROR;
    rx_state_ = RX_STATE_ERROR;
  }

  return status;
}

TX_RETURN_CODES TransportLink::updateTx() {
  TX_RETURN_CODES status = TX_RETURN_CODES::UNINITIALIZED;

  if (tx_state_ == TX_STATE_IDLE && priority_.waiting) {
    active_ = &priority_.frame;
    priority_.waiting = false;
    tx_state_ = TX_STATE_SENDING;
    status = TX_RETURN_CODES::TX_ACK_TRANSMISSION_SUCCESS;
  } else if (tx_state_ == TX_STATE_IDLE && pending_.retry) {
    active_ = &pending_.frame;
    tx_state_ = TX_STATE_RETRY;
    pending_.retry = false;
    status = TX_RETURN_CODES::TX_RETRY_TRANSMISSION_SUCCESS;
  } else if (tx_state_ == TX_STATE_IDLE && normal_.waiting) {
    active_ = &normal_.frame;
    normal_.waiting = false;
    tx_state_ = TX_STATE_SENDING;
    status = TX_RETURN_CODES::TX_TRANSMISSION_SUCCESS;
  }

  switch (tx_state_) {
    case TX_STATE_IDLE:
      status = TX_RETURN_CODES::TX_IDLE_STATE;
      break;

    case TX_STATE_SENDING:
      tx_start_us_ = now();
      if (active_ != 0) {
        transmit(*active_);
        if (active_->ACK == TRANSPORT_ACK_TYPE::ACK_REQUEST) {
          pending_.frame = *active_;
          // A new acknowledged send must be able to retry even when an
          // earlier send already exhausted TX_MAX_RETRIES.
          pending_.waiting = true;
          pending_.retry = false;
          pending_.failed = false;
          pending_.retry_counter = 0;
          pending_.ack_timestamp = now();
          pending_.error = TX_RETURN_CODES::UNINITIALIZED;
        }
      }
      tx_state_ = TX_STATE_SUCCESS;
      break;

    case TX_STATE_RETRY:
      if (pending_.retry_counter < TX_MAX_RETRIES) {
        transmit(pending_.frame);
        pending_.retry_counter++;
        pending_.ack_timestamp = now();
        tx_state_ = TX_STATE_IDLE;
        status = TX_RETURN_CODES::RESENDING_MSG;
      } else {
        pending_.failed = true;
        pending_.error = TX_RETURN_CODES::ACK_NOT_RECEIVED;
        tx_state_ = TX_STATE_FAILED;
        status = TX_RETURN_CODES::TX_TRANSMISSION_ERROR;
      }
      break;

    case TX_STATE_SUCCESS:
      packet_id_++;
      tx_state_ = TX_STATE_IDLE;
      tx_elapsed_us_ = now() - tx_start_us_;
      break;

    case TX_STATE_FAILED:
      tx_state_ = TX_STATE_IDLE;
      status = TX_RETURN_CODES::TX_TRANSMISSION_ERROR;
      break;
  }

  if (pending_.waiting && !pending_.failed &&
      (now() - pending_.ack_timestamp) > ACK_WDT_TIMEOUT_US) {
    tx_state_ = TX_STATE_RETRY;
  }

  if (rx_ack_.valid) {
    if (pending_.frame.TYPE == rx_ack_.type && pending_.frame.ID == rx_ack_.id) {
      pending_.waiting = false;
      clearRxAck();
      if (ack_callback_ != 0) {
        ack_callback_();
      }
    } else {
      clearRxAck();
      tx_state_ = TX_STATE_FAILED;
      status = TX_RETURN_CODES::ACK_MISMATCHED;
      pending_.error = TX_RETURN_CODES::ACK_MISMATCHED;
    }
  }

  return status;
}

}  // namespace rover
