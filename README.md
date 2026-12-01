# RoverTransport

One UART transport for both rover boards. The ESP32 firmware in [tracked_rover](https://github.com/adampeirce1988/tracked_rover) and the Arduino Mega 2560 firmware in [Rover_real_time_interface_controler](https://github.com/adampeirce1988/Rover_real_time_interface_controler) can link against this library instead of keeping a private copy of the framer.

The bytes on the wire match the transport layer in `tracked_rover` `main` (the `esp32-ota` branch has the same transport sources). A frame encoded here decodes on the firmware that is already flashed, and the other way around.

This repository does not modify either of those projects. [docs/MIGRATION.md](docs/MIGRATION.md) is the switch-over note.

## Which boards

| Board | Where it shows up today | This library |
| --- | --- | --- |
| ESP32 (Espressif ESP32, `esp32dev`, "ESP32 WROOM DEV board") | `tracked_rover` default PlatformIO env, `TARGET_PLATFORM ESP32` | `examples/esp32_link` |
| ATmega2560 (`megaatmega2560`) | Controller repo. Also a compile-time branch inside `tracked_rover` `global_config.h` | `examples/mega2560_link` |

It is not an ESP8266 library. Neither repo mentions an ESP8266 board, toolchain, or `ARDUINO_ARCH_ESP8266` target. `tracked_rover` also has an Arduino UNO env. The UNO has no `Serial1`, and the Mega branch in `global_config.h` is spelled `MEGA2650`, so that UNO env is not a second transport target.

## What was duplicated, and what was not

The byte state machine exists once, in `tracked_rover/lib/transport_layer/`. The controller repo does not contain a second copy. Its `platformio.ini` builds a Mega 2560 image (speed sensor on pin 2, SSD1306 / INA226 experiments, debug `Serial` at 250000) and reserves `com_port_baud_rate` 115200, but it never frames a packet.

The part that already forked inside `tracked_rover` is the board block in `lib/config/global_config.h`:

- Both boards use `Serial` as the debug console and `Serial1` as the link, at 115200 8N1.
- The software loopback is 128 bytes on ESP32 and 64 bytes on the Mega branch.
- ESP32 stores version strings as `constexpr char[]`. The Mega branch uses string macros. Those strings are not part of the link.
- `DEBUG_PORT_RX_PIN` / `DEBUG_PORT_TX_PIN` (GPIO 16/17 on `main`, GPIO 3/1 on `esp32-ota`) are never passed to `Serial1.begin`. The link call is `COMS_PORT.begin(baud)` with no pins.

`update_last_valid_comms()` in the transmit state machine is the only call from the transport into the rest of the rover. This library takes that as a callback. Message type numbers (`messages.h`), vehicle state, and the debug printer stay in each firmware. `TYPE` is an opaque byte on the wire.

## Wire format

```
 offset  field     bytes
 0       START     1     0xFF
 1       TYPE      1     application id, not interpreted here
 2       ACK       1     0 normal, 1 request, 2 response, 3 nack
 3       ID        1     packet id, copied into the ACK
 4       DLC       1     payload length, 0..6
 5       PAYLOAD   DLC   raw bytes, not escaped
 5+DLC   CRC       1     CRC-8 over TYPE..payload, not over START
```

CRC-8, polynomial `0x07`, initial value `0`, not reflected, xor-out `0`. The update is the same left-shift used in `transport_internal.cpp`. Captured frames from `tracked_rover/test` still check:

```
FF 01 01 01 00 68
FF 01 02 01 00 D5
FF 8C 01 04 01 22 47
FF BC 00 03 01 45 23
```

There is no COBS and no endian swap. A `0xFF` inside the payload is legal because the frame length comes from `DLC`. A lost header can still resync on a payload `0xFF`; that is the existing format, left as-is.

Every field is one byte, so AVR and the ESP32 do not disagree about padding or endianness at this layer. `sizeof(Frame)` is 11 on both. The driver writes fields one by one and does not `memcpy` the struct. A multi-byte value inside the payload (the protocol comment for `MSG_SET_MOTOR_SPEED` describes an `int16_t` per motor) is packed by the protocol, not by this library. Both chips are little-endian, which is why the examples put a counter out low byte first.

Timing copied from `global_config.h`:

- 35 ms between bytes aborts a partial frame (`MSG_WDT_TIMEOUT_US`).
- 65 ms without a matching ACK resends (`ACK_WDT_TIMEOUT_US`).
- 3 resends after the original, then the send fails (`TX_MAX_RETRIES`).
- `updateRx()` reads at most one byte per call. Service it before the UART hardware buffer fills. At 115200 a byte is about 87 us.

ACK behaviour, same as the current state machine:

- `ACK_REQUEST` is delivered to the application and a priority response is queued (`ACK = 2`, same `TYPE` and `ID`, `DLC = 0`).
- `ACK_RESPONSE` is not delivered. A matching `TYPE` and `ID` clears the wait and runs the ack callback.
- `NORMAL_FRAME` and `NACK` are delivered and do not arm a retry.
- Priority order when the transmitter is idle: ack response, then retry, then the normal slot. There is one normal slot and one priority slot. `PENDING_ACK_QUEUE_SIZE` in `global_config.h` is unused; this library does not grow that into a queue.

## API

```cpp
#include <rover_transport.h>

uint32_t linkMicros() { return micros(); }

rover::ArduinoStreamPort port(Serial1);
rover::TransportLink link(port, linkMicros);

void setup() {
  Serial1.begin(115200);
  link.onAckValidated(update_last_valid_comms);  // optional
}

void loop() {
  link.updateRx();   // first
  link.updateTx();   // second
  rover::Frame frame;
  if (link.getFrame(frame)) {
    // frame.TYPE, ACK, ID, DLC, payload, CRC
  }
  link.queueMessage(type, rover::TRANSPORT_ACK_TYPE::ACK_REQUEST, dlc, data);
}
```

`queueMessage` returns false when `DLC > 6` or when `DLC > 0` and `data` is null. The old function read through that null pointer. Passing `ACK_RESPONSE` still ignores the id and payload and answers the last received id.

`encodeFrame` / `decodeFrame` / `crc8Update` are the pure codec. Host tests call them with no Arduino headers.

`TimedLoopback` is the baud-timed FIFO from `transport_fifo.cpp`. One byte moves from its TX ring to its RX ring per `update()`, after `(10 * 1000000) / baud` microseconds (86 us at 115200). Depth is 128 on ESP32 and 64 on the Mega, with one slot left empty. `transport_set_fifo()` in the compatibility header selects it.

### Compatibility calls

`#include <rover_transport_compat.h>` after the header that defines `COMS_PORT`. These keep the names in `transport.h`:

`transport_init`, `transport_set_fifo`, `transport_set_uart`, `transport_set_default`, `transport_queue_message`, `transport_get_frame`, `frame_available`, `update_rx_fsm`, `update_tx_fsm`, `set_tx_fault_injection_active`, `transport_get_tx_latency`, `transport_get_rx_latency`, `fifo_io_uart_engine_update`.

New, because the old code called into the rover by name:

- `transport_bind_serial(Serial1)` if `COMS_PORT` is not visible at the include.
- `transport_on_ack_validated(update_last_valid_comms)`.

`transport_init` is `bool`. The old header said `bool` and the old `.cpp` was `void`. It returns false when no serial port is bound. It still programs the loopback byte time.

## How to include it

Arduino IDE: symlink or copy this repo into `Arduino/libraries/RoverTransport`, then `#include <rover_transport.h>`. The library properties limit architectures to `avr` and `esp32`.

PlatformIO, git dependency (once this repo has a remote):

```ini
lib_deps =
    https://github.com/<owner>/RoverTransport.git
```

PlatformIO, submodule checked out at `lib/RoverTransport`:

```sh
git submodule add <this-repo-url> lib/RoverTransport
```

PlatformIO finds libraries under `lib/` with no `lib_deps` line. Do not also leave `lib/transport_layer/` in the project, or the old symbols collide.

A local path works for a side-by-side checkout:

```ini
lib_deps =
    symlink://../RoverTransport
```

## Build and test

Host codec and state-machine tests (no device, no PlatformIO):

```sh
make test
```

Firmware examples, PlatformIO installed:

```sh
make firmware
# or one board:
pio run -d examples/mega2560_link
pio run -d examples/esp32_link
```

`make firmware` expects `pio` at `~/.local/bin/pio`. Override with `make firmware PIO=/path/to/pio`.

The Mega example talks on `Serial1` (TX1 pin 18, RX1 pin 19) at 115200 and prints on `Serial`. The ESP32 example talks on `Serial1`. With no `-DROVER_LINK_RX_PIN` / `-DROVER_LINK_TX_PIN` it calls `Serial1.begin(115200)`, which is what `tracked_rover` does today. Set those macros to pass pins through. On Arduino-ESP32 4.0.0 (the core used to compile the example) UART1 then comes up on GPIO26 RX and GPIO27 TX. Older 2.x cores used GPIO9 and GPIO10.

GitHub Actions runs `make test` and both `pio run` invocations. See `.github/workflows/ci.yml`.

## Behaviour kept on purpose, and small fixes

Kept: one byte per `updateRx`, the extra service tick spent in the RX error state, ack priority, packet id starting at 1 and incrementing on the tick after a successful send, CRC computed before fault injection, ack frames not faulted, and the integer baud-time formula.

Changed, without changing a valid frame:

- `available()` is an `int`. The old function pointer returned `uint8_t`, so 256 buffered bytes looked like an empty UART.
- A new acknowledged send clears the "retries exhausted" flag. Previously one failed ack permanently disabled retry until reset.
- Transmit never reads past `payload[6]` when a fault forces `DLC` to 7. The old loop read one byte off the end of the array (the following `CRC` member, if the compiler packed the struct).
- Fault modes that pick a random payload byte do nothing when `DLC` is 0. The old code wrote `payload[0]`, which is not sent.
- `getFrame` leaves the output alone when no frame is ready. `transport_get_frame` still copies and clears, as before.
- Debug prints and `system.h` are not dependencies. Return codes are unchanged so `process_transport_rx_return_error` keeps working. A few enumerators (`INVALID_TYPE`, `ACK_RESPONSE_SENT`, `TX_PENDING_ACK`, `ACK_WDT_TIMEOUT`, `TX_BUFFER_OVERFLOW`) are still never returned; the old logger has cases for them.

## Provenance

Derived from `adampeirce1988/tracked_rover` `lib/transport_layer` and the transport section of `lib/config/global_config.h`. That repository has no license file. The controller repository is GPL-3.0 and does not contain this transport. Nothing in this tree is a claim about a license Adam has not chosen.

## Examples

- [examples/esp32_link](examples/esp32_link/esp32_link.ino) sends a little-endian counter as type `0xF3` with an ack request, prints received frames, and reports CRC, DLC, and byte-timeout errors. Until the first frame it prints that it is waiting.
- [examples/mega2560_link](examples/mega2560_link/mega2560_link.ino) is the same conversation on `Serial1`.

Both sketches are the bench pair. Tie them together (with a level shifter) and each side prints the other's counter. An ack request is answered inside the library, so the sender's ack callback would fire once the response arrives. Unplug the wire and the sender retries three times.
