# Switching the existing firmware over

Documentation only. Neither [tracked_rover](https://github.com/adampeirce1988/tracked_rover) nor [Rover_real_time_interface_controler](https://github.com/adampeirce1988/Rover_real_time_interface_controler) is modified by this repository.

The wire format does not change, so a board flashed with this library still talks to a board flashed with today's `lib/transport_layer`.

## tracked_rover (ESP32)

Today the link is `lib/transport_layer`, opened from `vehicle_state_machine.cpp` as:

```cpp
transport_set_default();
transport_init(COMS_PORT_BAUD);
```

`COMS_PORT` is `Serial1`. `COMS_PORT_BAUD` is 115200. Linking this library does not by itself put bytes on those pins. The boot state still calls `user_enable_simulation()`, and the next `run_simulations()` moves the live port onto the software FIFO. See [Software FIFO hides Serial1](#software-fifo-hides-serial1). `transport_set_fifo()` / `fifo_io_uart_engine_update()` still implement that loopback (128 bytes on ESP32).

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
- `PENDING_ACK_QUEUE_SIZE` (delete it; this library has one pending ack and does not implement that constant)
- `MAX_SERIAL_BUFFER_SIZE` (the library picks 128 on ESP32 and 64 on the Mega)

Keep `COMS_PORT`, `COMS_PORT_BAUD`, `DEBUG_PORT`, and the version strings. They are board setup, not the frame format. `TARGET_PLATFORM` is no longer required to compile the transport. The `MEGA2650` spelling can go away with that block.

Do not move `messages.h` into this library. Type ids are the protocol. The Mega firmware does not have that map yet; copy `messages.h` when the Mega side starts handling commands, not as part of the framer.

### 4. Build the ESP32 env

```sh
pio run -e esp32dev
```

On ESP32, `transport_init` / `transport_start` calls `rover_transport_begin(port, baud)`, which opens `COMS_PORT` on `ROVER_TRANSPORT_RX_PIN` and `ROVER_TRANSPORT_TX_PIN` (GPIO26 RX, GPIO27 TX). It does not call `begin(baud)` alone, so a core upgrade cannot move UART1 onto GPIO6–11. Change the pads with `build_flags` (`-DROVER_TRANSPORT_RX_PIN` / `-DROVER_TRANSPORT_TX_PIN`) when the compatibility `transport_init` path starts the port. A sketch that owns the port itself calls `rover_transport_begin(Serial1, baud, rx, tx)` and does not also call `transport_start`. That function returns false, and does not call `begin`, when a pin is negative, when either pin is GPIO6–11, or when TX is input-only GPIO34–39. GPIO34–39 are accepted as RX. The Mega has no pin arguments: `transport_start` calls `Serial1.begin(baud)` and the pads stay TX1=18, RX1=19.

### Software FIFO hides Serial1

`lib/system/vehicle_state_machine.cpp`, in `VEHICLE_STATE::BOOTING`, does this today:

```cpp
transport_set_default();          // select the UART
transport_init(COMS_PORT_BAUD);   // Serial1.begin
user_enable_simulation();         // marked delete once the web UI owns it
```

`user_enable_simulation()` in `lib/simulation/simulation.cpp` sets `fifo_user_requested`. `run_core_functions()` ticks the transport first, then calls `run_simulations()`. On the loop after boot, `run_simulations()` sees the request, calls `transport_set_fifo()`, and from then on `update_rx_fsm` / `update_tx_fsm` read and write the in-RAM loopback. `fifo_io_uart_engine_update()` copies TX bytes back to RX. `Serial1` is open and silent.

What the ESP32 firmware has to change when it adopts this library, so the harness is the link under test:

- Remove `user_enable_simulation()` from the booting state. Leave `transport_set_default()` and `transport_init(COMS_PORT_BAUD)` so `Serial1` stays selected.
- Keep `run_simulations()`, `request_fifo_test_simulation()`, and `transport_set_fifo()` for a self-test that asks for the loopback. Clearing that request makes `run_simulations()` call `transport_set_uart()` again.
- Do not delete the FIFO. The library still provides it. The boot path is what hides the UART, not the existence of the loopback.

This repository does not make that edit. `tracked_rover` stays as it is.

## Rover_real_time_interface_controler (Mega 2560)

As of `a78e696` (15 November 2026) this firmware does not speak the link. `src/main.cpp` starts debug `Serial` at 250000 and runs the speed sensor and the plotter. `platformio.ini` sets `monitor_speed` to 115200, so the plotter baud and the monitor baud disagree. `com_port_baud_rate` is 115200 and unused. There is no `Serial1.begin`, no transport tick, no `messages.h`, and no command handlers.

Still required before the Mega can use this library:

1. **Serial1 init.** In `setup()`, call `Serial1.begin(com_port_baud_rate)` (115200). TX1 is pin 18 and RX1 is pin 19. Leave `Serial.begin(debug_baud_rate)` on the plotter. Do not pass RX/TX pins. `rover_transport_begin(port, baud, rx, tx)` is ESP32-only and is not declared here.
2. **Transport tick.** At the top of `loop()`, call `updateRx()` then `updateTx()` (or `link.updateRx()` / `link.updateTx()`) every pass, before work that can block. One byte is consumed per `updateRx`. The Mega hardware UART buffer is 64 bytes.
3. **`messages.h`.** Copy `tracked_rover/lib/protocol_layer/messages.h` into the Mega project, or into a later protocol library. Do not put that map in RoverTransport. `TYPE` stays an opaque byte in this library.
4. **Command handlers.** Nothing on the Mega acts on a received `TYPE` yet. After `getFrame`, dispatch the types the Mega should execute (motor speed, emergency stop, and the rest of the copied map). Payload layout for `MSG_SET_MOTOR_SPEED` is still only a comment in `messages.h`: `int16_t` per motor. Both CPUs are little-endian. This library does not pack that struct.

`src/main.cpp` reads the speed sensor on pin D2 (INT4). The interrupt table in `speed_sensor.cpp` lists INT2 on D19 and INT3 on D18, but only INT4 is enabled. Enabling INT2 or INT3 later would take the UART pins. Do not call the link from `ISR(INT4_vect)`.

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
    // command handler for frame.TYPE (needs messages.h; none exist yet)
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

### 3. Build

```sh
pio run -e megaatmega2560
```

## Wiring

```
Mega pin 18 TX1  -- resistor divider -->  ESP32 GPIO26 (RX)
Mega pin 19 RX1  <----------------------  ESP32 GPIO27 (TX, 3.3 V, direct)
Mega GND         ------------------------  ESP32 GND
```

Both ends are 115200 8N1. Mega TX1 is 5 V. GPIO26 is not 5 V tolerant, so Mega TX to ESP32 RX is a resistor divider. A typical divider is 1 kΩ from pin 18 to GPIO26 and 2 kΩ from GPIO26 to ground, which is about 3.3 V from 5 V. Mega RX1 reading ESP32 GPIO27 (3.3 V) directly is generally fine. Share ground.

The configured ESP32 pads are `ROVER_TRANSPORT_RX_PIN` 26 and `ROVER_TRANSPORT_TX_PIN` 27. To move them, set the macros in `build_flags` or call `rover_transport_begin(Serial1, baud, rx, tx)` on the ESP32 only. GPIO6–11 are rejected for either direction. GPIO34–39 are input-only: allowed as RX, rejected as TX. `DEBUG_PORT_RX_PIN` / `DEBUG_PORT_TX_PIN` in `tracked_rover` (GPIO 16/17 on `main`, GPIO 3/1 on `esp32-ota`) are not the link pins and are not read by this library. The Mega offers no pin override.

`examples/esp32_link` pins `platform = espressif32@9.0.0` (Arduino-ESP32 4.0.0). That version is provisional. Older 2.x cores defaulted UART1 to GPIO9/GPIO10, which this library will not select.

## What you can check before flashing both

`make test` replays four reference frames from the file `test` at the root of `tracked_rover` `main` commit `99be3349e7c7fb0b4143e90a674359c7a82ec080` (lines 1–5; not a `test/` directory, and not present on `esp32-ota`). It also checks ack, retry after an exhausted resend, `available()` above 255, a DLC of 7 on transmit, and a two-port exchange. After one side is switched, the other side can stay on the old `lib/transport_layer` and still parse those frames.

## Open point

The PlatformIO / Arduino-ESP32 version is not chosen. This tree pins `espressif32@9.0.0` (Arduino-ESP32 4.0.0) so the measured build can be repeated. Licence is GPL-3.0. ESP32 UART1 defaults are GPIO26 RX and GPIO27 TX.

- `user_enable_simulation()` in the ESP32 boot state still hides Serial1 until that call is removed. The steps are under [Software FIFO hides Serial1](#software-fifo-hides-serial1).
- The UNO env in `tracked_rover/platformio.ini` is not served by this library.
- `transport_get_frame` still copies the RX struct when the application forgot to check `frame_available()`. New code should use `TransportLink::getFrame`, which returns false instead.
