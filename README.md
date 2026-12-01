# RoverTransport

Copyright (C) 2026 Adam Peirce. Licensed under the GNU GPL v3.0. See [LICENSE](LICENSE).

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

CRC-8, polynomial `0x07`, initial value `0`, not reflected, xor-out `0`. The update is the same left-shift used in `transport_internal.cpp`. These four frames are reference vectors taken from the serial-monitor log committed as the file `test` (there is no `test/` directory) at the root of `tracked_rover` `main`, commit `99be3349e7c7fb0b4143e90a674359c7a82ec080` (2026-08-17, also the tip of `built-in-trasmission-self-test`). They are lines 1–5 of that log. The log prints hex without leading zeros, so `1` is `0x01`. `esp32-ota` (`0cf7f139`) does not contain the file.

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
- Priority order when the transmitter is idle: ack response, then retry, then the normal slot. One normal slot, one priority slot, one pending ack. `PENDING_ACK_QUEUE_SIZE` is not part of this library.

## API

```cpp
#include <rover_transport.h>

uint32_t linkMicros() { return micros(); }

rover::ArduinoStreamPort port(Serial1);
rover::TransportLink link(port, linkMicros);

void setup() {
#if defined(ESP32)
  // Defaults GPIO26 RX / GPIO27 TX. Optional pads:
  // rover_transport_begin(Serial1, 115200, 16, 17);
  rover_transport_begin(Serial1, 115200);
#else
  Serial1.begin(115200);  // Mega TX1=18, RX1=19, not configurable
#endif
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

`queueMessage` returns false when `DLC > 6`, and when `DLC > 0` with a null `data` pointer. The old `pack_message` does not read a null pointer: if `data` is null it skips the copy (`transport_internal.cpp`) and still sends, with the payload left at the zeros written by `flush_struct`. Refusing that call is local to this library. A caller that passes a real buffer is unchanged. Passing `ACK_RESPONSE` still ignores the id and payload and answers the last received id.

`encodeFrame` / `decodeFrame` / `crc8Update` are the pure codec. Host tests call them with no Arduino headers.

`TimedLoopback` is the baud-timed FIFO from `transport_fifo.cpp`. One byte moves from its TX ring to its RX ring per `update()`, after `(10 * 1000000) / baud` microseconds (86 us at 115200). Depth is 128 on ESP32 and 64 on the Mega, with one slot left empty. `transport_set_fifo()` in the compatibility header selects it.

### Compatibility calls

`#include <rover_transport_compat.h>` after the header that defines `COMS_PORT`. These keep the names in `transport.h`:

`transport_init`, `transport_set_fifo`, `transport_set_uart`, `transport_set_default`, `transport_queue_message`, `transport_get_frame`, `frame_available`, `update_rx_fsm`, `update_tx_fsm`, `set_tx_fault_injection_active`, `transport_get_tx_latency`, `transport_get_rx_latency`, `fifo_io_uart_engine_update`.

New, because the old code called into the rover by name:

- `transport_bind_serial(Serial1)` if `COMS_PORT` is not visible at the include.
- `transport_on_ack_validated(update_last_valid_comms)`.

`transport_init` is `bool`. The old header said `bool` and the old `.cpp` was `void`. It returns false when no serial port is bound, or when the ESP32 pins are rejected. On ESP32 it calls `rover_transport_begin` with `ROVER_TRANSPORT_RX_PIN` / `ROVER_TRANSPORT_TX_PIN`. On the Mega it calls `Serial1.begin(baud)` and ignores pin macros. It still programs the loopback byte time.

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

The Mega example talks on `Serial1` (TX1 pin 18, RX1 pin 19) at 115200 and prints on `Serial`. Those pads are fixed in the chip. The ESP32 example calls `rover_transport_begin(Serial1, baud)`, which uses `ROVER_TRANSPORT_RX_PIN` / `ROVER_TRANSPORT_TX_PIN` (GPIO26 RX, GPIO27 TX). Override either macro, or pass pads to `rover_transport_begin(port, baud, rx, tx)`. GPIO6–11 fail the build and make `rover_transport_begin` return false. GPIO34–39 are input-only: legal as RX, rejected as TX, at compile time for the macros and at run time for `rover_transport_begin` arguments. `transport_start()` on ESP32 uses the same call, so `transport_init` does not follow a core UART1 default.

Linking the library into `tracked_rover` does not by itself drive those pins. `VEHICLE_STATE::BOOTING` in `lib/system/vehicle_state_machine.cpp` calls `user_enable_simulation()` after `transport_init`. That sets `fifo_user_requested`. `run_simulations()` then calls `transport_set_fifo()`, and the state machines talk to the in-RAM loopback instead of `Serial1`. To use the harness, remove that boot call and leave `transport_set_default()` / `transport_init(COMS_PORT_BAUD)` in place. Keep the FIFO for an explicit self-test (`request_fifo_test_simulation()`), which `run_simulations()` puts back on the UART when the request is cleared. The firmware change is described in [docs/MIGRATION.md](docs/MIGRATION.md). This repository does not edit `tracked_rover`.

`examples/esp32_link/platformio.ini` pins `platform = espressif32@9.0.0` (Arduino-ESP32 4.0.0). That pin is provisional: it is the version the size table below was built with, and the owner has not chosen a final platform. The Mega example pins `atmelavr@5.3.0` for the same reason.

Measured with `pio run` on those pins (sketch plus Arduino core, not the library alone):

| Environment | Toolchain | Flash | RAM |
| --- | --- | --- | --- |
| `megaatmega2560` | atmelavr 5.3.0, avr-gcc 7.3.0, Arduino AVR 5.4.0 | 6632 / 253952 bytes | 671 / 8192 bytes |
| `esp32dev` | espressif32 9.0.0, Arduino-ESP32 4.0.0, xtensa-esp-elf 15.2.0 | 288053 / 1310720 bytes | 23360 / 327680 bytes |

`.github/workflows/ci.yml` runs `make test` and both `pio run` invocations, and prints the `RAM:` / `Flash:` lines. Origin does not execute that file on its own. A CI app installed on this repository (Depot, Buildkite, CircleCI, or another Origin CI app) has to run it and report check runs. None is connected: `checks` on `main` is empty.

## Behaviour kept on purpose, and small fixes

Kept: one byte per `updateRx`, the extra service tick spent in the RX error state, ack priority, packet id starting at 1 and incrementing on the tick after a successful send, CRC computed before fault injection, ack frames not faulted, and the integer baud-time formula.

Changed, without changing a valid frame:

- `available()` is an `int`. The old function pointer returned `uint8_t`, so 256 buffered bytes looked like an empty UART.
- A new acknowledged send clears the "retries exhausted" flag. Previously one failed ack permanently disabled retry until reset.
- Transmit never reads past `payload[6]` when a fault forces `DLC` to 7. The old loop read one byte off the end of the array (the following `CRC` member, if the compiler packed the struct).
- Fault modes that pick a random payload byte do nothing when `DLC` is 0. The old code wrote `payload[0]`, which is not sent.
- `getFrame` leaves the output alone when no frame is ready. `transport_get_frame` still copies and clears, as before.
- Debug prints and `system.h` are not dependencies. Return codes are unchanged so `process_transport_rx_return_error` keeps working. A few enumerators (`INVALID_TYPE`, `ACK_RESPONSE_SENT`, `TX_PENDING_ACK`, `ACK_WDT_TIMEOUT`, `TX_BUFFER_OVERFLOW`) are still never returned; the old logger has cases for them.

## Wiring

```
Mega pin 18 TX1  -- resistor divider -->  ESP32 GPIO26 (RX)
Mega pin 19 RX1  <----------------------  ESP32 GPIO27 (TX, 3.3 V, direct)
Mega GND         ------------------------  ESP32 GND
```

Mega TX1 is 5 V and GPIO26 is not 5 V tolerant, so that wire is a resistor divider. A 1 kΩ series resistor from the Mega pin and a 2 kΩ resistor from GPIO26 to ground is a typical divider (about 3.3 V from 5 V). Mega RX1 reading the ESP32's 3.3 V TX directly is generally fine. Share ground. If `ROVER_TRANSPORT_RX_PIN` / `ROVER_TRANSPORT_TX_PIN` change, the divider stays on the Mega TX side of whatever pad is the ESP32 RX.

## Open decision

The PlatformIO / Arduino-ESP32 version is still open. `espressif32@9.0.0` (Arduino-ESP32 4.0.0) stays pinned so a rebuild of this tree matches the size table, and it is not a final toolchain choice.

Licence is GPL-3.0. UART1 defaults are GPIO26 RX and GPIO27 TX, overridable on the ESP32 only.

## Provenance

Derived from `adampeirce1988/tracked_rover` `lib/transport_layer` and the transport section of `lib/config/global_config.h`. This library is GPL-3.0, which is the owner's choice for the shared module. The controller repository is also GPL-3.0 and does not contain this transport.

## Examples

- [examples/esp32_link](examples/esp32_link/esp32_link.ino) sends a little-endian counter as type `0xF3` with an ack request, prints received frames, and reports CRC, DLC, and byte-timeout errors. Until the first frame it prints that it is waiting.
- [examples/mega2560_link](examples/mega2560_link/mega2560_link.ino) is the same conversation on `Serial1`.

Both sketches are the bench pair. Tie them together with the divider above and each side prints the other's counter. An ack request is answered inside the library, so the sender's ack callback fires once the response arrives. Unplug the wire and the sender retries three times.
