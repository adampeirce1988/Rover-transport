# Switching the existing firmware over

Documentation only. Neither [tracked_rover](https://github.com/adampeirce1988/tracked_rover) nor [Rover_real_time_interface_controler](https://github.com/adampeirce1988/Rover_real_time_interface_controler) is modified by this repository.

The wire format does not change, so a board flashed with this library still talks to a board flashed with today's `lib/transport_layer`.

## tracked_rover (ESP32)

Today the link is `lib/transport_layer`, opened from `vehicle_state_machine.cpp` as:

```cpp
transport_set_default();
transport_init(COMS_PORT_BAUD);
```

`COMS_PORT` is `Serial1`. `COMS_PORT_BAUD` is 115200. The boot path then calls `user_enable_simulation()`, and `run_simulations()` swaps the live port to the software FIFO. Until that call is removed, the UART pins stay quiet even after this library is linked. That is existing behaviour, not a change in the library. `transport_set_fifo()` / `fifo_io_uart_engine_update()` still implement that loopback (128 bytes on ESP32).

### 1. Depend on the library

Submodule:

```sh
git submodule add <this-repo-url> lib/RoverTransport
```

Or in `platformio.ini`:

```ini
lib_deps =
    symlink://../RoverTransport
```

Use a git URL instead of `symlink://` when the library is not checked out next to the firmware.

### 2. Stop compiling the old sources

Remove `lib/transport_layer/` (or stop listing it). Leaving both defines `update_rx_fsm`, `Frame`/`frame`, and the CRC twice.

Headers that include `transport.h` should include `rover_transport_compat.h` instead. From `main` that is:

- `lib/logs/logger.h`
- `lib/protocol_layer/tx_protocol.cpp`
- `lib/protocol_layer/rx_protocol.cpp`
- `lib/system/system_core.cpp` (via the functions it calls)
- `lib/system/vehicle_state_machine.cpp`
- `lib/simulation/simulation.cpp`
- `lib/self_test/test_packet_timing.cpp`
- `lib/self_test/test_packet_error_injection.cpp`
- `lib/self_test/self_test_internal.cpp`

Include `global_config.h` before the compatibility header so `COMS_PORT` is visible. `transport_init` then binds `COMS_PORT` itself:

```cpp
#include "global_config.h"
#include <rover_transport_compat.h>

void onBoot() {
  transport_set_default();
  transport_init(COMS_PORT_BAUD);
  transport_on_ack_validated(update_last_valid_comms);
}
```

`transport_on_ack_validated` replaces the direct call to `update_last_valid_comms()` that used to live in `transport_tx_fsm.cpp`. Without it, a good ack no longer refreshes the vehicle comms watchdog.

`update_rx_fsm` / `update_tx_fsm` stay in that order inside `run_core_functions()`. `rx_message_task_dispatcher()` can keep using `frame_available()`, `transport_get_frame()`, and `frame protocol_frame`. `transport_queue_message(...)` in `tx_protocol.cpp` is unchanged. Fault injection keeps `set_tx_fault_injection_active(TX_FAULT_MODE::CRC_CHANGE, value)`.

Return-code names and numeric values match, so `process_transport_rx_return_error` and `process_transport_tx_return_error` do not need new cases. Latency getters keep the same `uint16_t` saturation.

### 3. Trim `global_config.h`

The library owns these. Delete them from the project once every call site uses `rover::` or the compatibility names, so the two definitions cannot drift:

- `MAX_PAYLOAD_LEN` (6)
- `MSG_WDT_TIMEOUT_US` (35000)
- `ACK_WDT_TIMEOUT_US` (65000)
- `TX_MAX_RETRIES` (3)
- `DEFAULT_TRANSPORT` / `DEFAULT_TRANSPORT_STR`
- `PENDING_ACK_QUEUE_SIZE` (unused; the link has one pending ack, not a queue of 2)
- `MAX_SERIAL_BUFFER_SIZE` (the library picks 128 on ESP32 and 64 on the Mega)

Keep `COMS_PORT`, `COMS_PORT_BAUD`, `DEBUG_PORT`, and the version strings. They are board setup, not the frame format. `TARGET_PLATFORM` is no longer required to compile the transport. The `MEGA2650` spelling can go away with that block.

Do not move `messages.h` into this library. Type ids are the protocol. The Mega firmware does not have that map yet; copy `messages.h` when the Mega side starts handling commands, not as part of the framer.

### 4. Build the ESP32 env

```sh
pio run -e esp32dev
```

`transport_init` calls `HardwareSerial::begin(baud)` on `COMS_PORT`. That is the same `Serial1.begin(115200)` as `uart_begin` today, including no pin arguments. Which GPIOs that selects depends on the installed core. See the wiring section.

## Rover_real_time_interface_controler (Mega 2560)

This tree has nowhere to delete a transport. `src/main.cpp` reads the speed sensor on pin D2 (INT4) and plots on `Serial` at `debug_baud_rate` 250000. `com_port_baud_rate` is already 115200 and unused. `Serial1` (TX1 = pin 18, RX1 = pin 19) is free. The interrupt table in `speed_sensor.cpp` lists INT2 on D19 and INT3 on D18, but only INT4 is enabled. Enabling INT2 or INT3 later would take the UART pins.

### 1. Depend on the library

Same submodule or `lib_deps` as above. The existing Adafruit `lib_deps` stay.

### 2. Open Serial1 beside the plotter

Leave `Serial.begin(debug_baud_rate)` alone. Add the link next to it:

```cpp
#include "config.h"
#include <rover_transport.h>

static uint32_t linkMicros() { return static_cast<uint32_t>(micros()); }

static rover::ArduinoStreamPort link_port(Serial1);
static rover::TransportLink link(link_port, linkMicros);

void setup() {
  Serial.begin(debug_baud_rate);
  Serial1.begin(com_port_baud_rate);
  init_speed_sensor_interrupt();
}

void loop() {
  link.updateRx();
  link.updateTx();

  rover::Frame frame;
  if (link.getFrame(frame)) {
    // hand TYPE / payload to whatever replaces rx_message_task_dispatcher()
  }

  process_speed_sensor_data();
  update_serial_ploter();
}
```

Call `updateRx` / `updateTx` every loop, before work that can block for tens of milliseconds. The OLED sketch in `lib/old_arduino_code.cpp` is not on this path. `display.display()` in that file can stall long enough to overflow the 64-byte Mega UART buffer. Keep the link loop moving if that code is revived.

The compatibility header works here too. There is no `COMS_PORT` macro unless you add one:

```cpp
#define COMS_PORT Serial1
#include <rover_transport_compat.h>
```

The class API above is the better fit, because this firmware never had `transport_init`.

### 3. Share message ids when handlers exist

When the Mega starts executing commands, both sides need the same `TYPE` values. Copy `tracked_rover/lib/protocol_layer/messages.h` into the Mega project (or a later protocol library). Do not fold that map into RoverTransport. Payload layout for `MSG_SET_MOTOR_SPEED` is still only a comment in that header: `int16_t` per motor, and both CPUs are little-endian. Nothing in the current transport code packs that struct.

### 4. Build

```sh
pio run -e megaatmega2560
```

## Wiring

```
Mega pin 18 TX1  -- level shifter -->  ESP32 Serial1 RX
Mega pin 19 RX1  <-- level shifter --  ESP32 Serial1 TX
Mega GND         --------------------  ESP32 GND
```

Both ends are 115200 8N1. Mega TX is 5 V. ESP32 inputs are not 5 V tolerant. A resistor divider or a shifter belongs on Mega TX to ESP32 RX. ESP32 TX at 3.3 V is usually read as high by the Mega, but it is close to the Mega VIH. The current sources do not document a shifter because the ESP32 image boot-loops into the software FIFO and the Mega image does not open `Serial1` yet.

`tracked_rover` never passes pins to `Serial1.begin`. `DEBUG_PORT_RX_PIN` / `DEBUG_PORT_TX_PIN` (GPIO 16/17, or GPIO 3/1 on the `esp32-ota` branch) are not applied to `Serial1`.

The classic ESP32 variant in Arduino-ESP32 4.0.0 defines UART1 defaults in `HardwareSerial.h` as GPIO26 RX and GPIO27 TX, and the comment there says the defaults are arbitrary. Older 2.x cores used GPIO9 RX and GPIO10 TX, which are flash pins on WROOM. `tracked_rover/platformio.ini` does not pin `platform = espressif32@x`, so a rebuild can move the pins. `examples/esp32_link` can take `-DROVER_LINK_RX_PIN` and `-DROVER_LINK_TX_PIN` without changing the frame format. Use the pins the harness is actually wired to.

## What you can check before flashing both

`make test` in this repo replays four frames copied from `tracked_rover/test` and checks ack, retry, resync, and a two-port exchange. After one side is switched, the other side can stay on the old `lib/transport_layer` and still parse those frames.

## Open points

- ESP32 `Serial1` pins are not in the rover source. Core 4.0.0 would bring UART1 up on GPIO26/GPIO27. Do not guess them from `DEBUG_PORT_RX_PIN`.
- `user_enable_simulation()` in the ESP32 boot state hides the UART. Remove it when the harness is the thing under test.
- `tracked_rover` publishes no license. Agree one before this library is pushed to a public remote other than a private mirror.
- The UNO env in `tracked_rover/platformio.ini` is not served by this library.
- `transport_get_frame` still copies the RX struct when the application forgot to check `frame_available()`. New code should use `TransportLink::getFrame`, which returns false instead.
