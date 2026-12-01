# RoverLink

Copyright (C) 2026 Adam Peirce. GPL-3.0. See [LICENSE](LICENSE).

One small library for the UART between an ESP32 (`esp32dev`) and an Arduino Mega 2560. A sketch keeps a single object:

```cpp
RoverLink rover(Serial1);   // any name you like, except link on the ESP32
rover.begin();                // 250000 baud
rover.send(0xF3, data, 2);    // queue a message
rover.update();               // call this from loop()
```

The ESP32 Arduino core already has a C function called `link()`, so a variable with that name does not compile there. `rover` is used below for that reason. Any other name is fine.

The bytes on the wire are the same ones the rover firmware already uses, so a new board can still talk to an older one. Both ends must use the same baud. Older firmware used 115200; this library defaults to 250000. Set `baud` (below) when you need the old speed.

The whole library is `src/RoverLink.h` and `src/RoverLink.cpp`. It needs only Arduino.

## Wiring

Mega TX is 5 V. ESP32 GPIO pins are not 5 V tolerant, so Mega TX goes through a divider. 1 kΩ from the Mega pin, then 2 kΩ down to ground, lands at about 3.3 V. ESP32 TX is 3.3 V and can go straight into Mega RX. Join the grounds.

```
Mega pin 18 (TX1) ---- 1k ----+---- ESP32 GPIO26 (RX)
                              |
                             2k
                              |
                             GND

Mega pin 19 (RX1) <--------------- ESP32 GPIO27 (TX)
Mega GND ------------------------- ESP32 GND
```

Mega `Serial1` is always pin 18 (TX) and pin 19 (RX). Those pads cannot move.

On the ESP32 the default is RX GPIO26 and TX GPIO27. You can pick other pins in the config. Do not use GPIO6–11 (they are connected to the flash chip). GPIO34–39 can receive but cannot transmit. `begin()` returns false for those, and does not start the UART.

## Mega sketch

```cpp
#include <RoverLink.h>

RoverLink rover(Serial1);

void setup() {
  Serial.begin(115200);   // USB console
  rover.begin();          // Serial1, 250000 baud, pins 18 and 19
}

void loop() {
  rover.update();
  RoverFrame frame;
  if (rover.read(frame)) {
    // frame.type, frame.data[0 .. frame.length)
  }
}
```

The file [examples/mega2560_link/mega2560_link.ino](examples/mega2560_link/mega2560_link.ino) is the same thing with a counter it sends twice a second.

## ESP32 sketch

```cpp
#include <RoverLink.h>

RoverLink rover(Serial1);

void setup() {
  Serial.begin(115200);
  if (!rover.begin()) {
    // GPIO6-11, or TX on GPIO34-39
    return;
  }
}

void loop() {
  rover.update();
  RoverFrame frame;
  if (rover.available()) {
    rover.read(frame);
  }
}
```

[examples/esp32_link/esp32_link.ino](examples/esp32_link/esp32_link.ino) is the matching counter sketch. Flash one board with each example, wire them as above, and each side prints the other's counter. Unplug the wire and the sender retries three times, then prints that the ack did not arrive.

## Sending and receiving

`send` queues one message. It returns false if `length` is over 6, if `data` is null while `length` is not 0, or if a message is already waiting (call `update()` so it can go out).

```cpp
rover.send(0xF3, data, 2);                        // normal frame
rover.send(0xF3, data, 2, ROVER_ACK_REQUEST);     // ask for a confirmation
```

An ack request is retried for you. Pass a function to hear that it landed. Keep that function short, and do not call `update()` from it.

```cpp
void confirmed() { /* the other board got the last request */ }
rover.onAck(confirmed);
```

When a request arrives, the library answers it (same type and id, ack = 2, no data) before it sends your next message. That answer is not returned by `read()`. Normal frames, requests, and NACKs are.

Call `update()` every pass through `loop()`. It reads the UART, writes at most one frame, and returns `ROVER_OK` or a reason a frame was dropped: `ROVER_ERR_CRC`, `ROVER_ERR_GAP`, `ROVER_ERR_LENGTH`, `ROVER_ERR_ACK`, or `ROVER_ERR_NO_ACK` when the retries run out.

`update()` holds one received frame until `read()`. If another is already in the UART, it stays there until you read, so call `read()` whenever `available()` is true. The Mega UART buffer is 64 bytes (a few milliseconds at 250000 baud). Do not sit in `delay()` between updates.

## Settings

All of them live in `RoverLinkConfig`. A normal sketch never fills one in.

| Field | Default | What it does |
| --- | --- | --- |
| `baud` | 250000 | Link speed. Both boards must match. Use 115200 for older rover firmware. |
| `rxPin` | 26 | ESP32 receive pin. The Mega ignores this (pin 19). |
| `txPin` | 27 | ESP32 transmit pin. The Mega ignores this (pin 18). |
| `retries` | 3 | Extra sends after the first when no ack comes back. |
| `retryMs` | 65 | How long to wait for an ack before sending again. |
| `byteGapMs` | 35 | Drop a half-received frame if the next byte is later than this. |

```cpp
RoverLinkConfig cfg;     // starts at the defaults above
cfg.baud = 115200;
cfg.rxPin = 16;
cfg.txPin = 17;
rover.begin(cfg);

// or change one thing:
rover.setBaud(115200);
rover.setPins(16, 17);             // false if the ESP32 cannot use the pin
rover.setRetries(3, 65);
rover.setByteGap(35);
rover.begin();
```

`setBaud` and a successful `setPins` take effect straight away when the link is already open. On the Mega `setPins` only stores the numbers; the chip cannot move Serial1.

## Fault injection

This is the old diagnostics injector (`set_tx_fault_injection_active`). It is compiled in on both boards and does nothing until you arm it. `send()` then checks one flag. Automatic ack replies are left alone, so the link still answers the other board.

The checksum is written first, then the chosen field is changed. A retry sends that same damaged frame again. The mode numbers are the old `TX_FAULT_MODE` values.

| Mode | Number | What changes |
| --- | --- | --- |
| `ROVER_FAULT_OFF` | 0 | nothing |
| `ROVER_FAULT_TYPE` | 1 | type byte becomes `value` |
| `ROVER_FAULT_ACK` | 2 | ack byte becomes `value` |
| `ROVER_FAULT_ID` | 3 | id byte becomes `value`, so the real ack no longer matches |
| `ROVER_FAULT_LENGTH` | 4 | length becomes a different value, 0 to 6 |
| `ROVER_FAULT_LENGTH_OVER` | 5 | length byte becomes 7 |
| `ROVER_FAULT_CRC_BIT` | 6 | one bit of the CRC flips |
| `ROVER_FAULT_CRC` | 7 | CRC byte becomes `value` |
| `ROVER_FAULT_DATA_BIT` | 8 | one payload bit flips |
| `ROVER_FAULT_DATA` | 9 | one payload byte is replaced |

`count` is how many queued frames to damage (1 is the old one-shot). `0` keeps going until `clearFaults()`. `every` damages each Nth `send()`. The old self-test counted that itself; a diag line can set it here. The injector does not delay a frame or throw one away. Changing the id or the ack byte is what makes an ack look missing.

```cpp
// USB serial line from a diag terminal: "fault 7 0" or "fault off" or "fault?".
void handleDiag(const char* line) {
  if (strcmp(line, "fault off") == 0) {
    rover.clearFaults();
    return;
  }
  if (strcmp(line, "fault?") == 0) {
    RoverFaultStats stats = rover.faultStats();
    Serial.print(F("applied "));
    Serial.println(stats.applied);
    return;
  }
  if (strncmp(line, "fault ", 6) == 0) {
    RoverFaultConfig cfg;
    cfg.mode = static_cast<RoverFault>(atoi(line + 6));  // 1..9, same as before
    const char* value = strchr(line + 6, ' ');
    cfg.value = (value == nullptr) ? 0 : atoi(value + 1);
    cfg.count = 1;   // next frame only
    rover.setFaults(cfg);
  }
}
```

## Testing with no wires

`RoverFifo` is the old software FIFO. Bytes you send are queued, and `fifo.update()` moves one of them into the receive side after the time that byte would have taken on a real UART (86 microseconds at 115200, 40 at the default 250000). One slot in the ring is left empty. The depth is 128 bytes on the ESP32 and 64 on the Mega. Nothing is allocated if your sketch never creates one.

Call `fifo.update()` once per loop, after `rover.update()`. Fault injection still runs, so a diag or self-test can damage frames and watch them come back.

```cpp
RoverFifo fifo;            // transmitted bytes come back here
RoverLink rover(fifo);

void setup() {
  rover.begin();
}

void loop() {
  rover.update();
  fifo.update();
  RoverFrame frame;
  if (rover.read(frame)) {
    // our own frame, looped back
  }
}
```

To pretend two boards are connected, point each fifo at the other:

```cpp
RoverFifo toRight;
RoverFifo toLeft;
toRight.setPeer(toLeft);
toLeft.setPeer(toRight);
RoverLink left(toRight);
RoverLink right(toLeft);
```

`clearPeer()` makes a fifo loop back to itself again.

## Frame format

| Offset | Field | Bytes | |
| --- | --- | --- | --- |
| 0 | Start | 1 | `0xFF` |
| 1 | Type | 1 | your message id, not looked at here |
| 2 | Ack | 1 | 0 normal, 1 request, 2 response, 3 NACK |
| 3 | Id | 1 | packet number, copied into the ack |
| 4 | Length | 1 | payload length, 0 to 6 |
| 5 | Data | length | raw bytes, not escaped |
| 5 + length | CRC | 1 | CRC-8 over type through data, not over the start byte |

CRC-8, polynomial `0x07`, start value 0, not reflected, xor-out 0. A data byte may be `0xFF`. The length field says where the frame ends, so that byte does not start a new frame.

These four frames are taken from the rover's own serial log, so an encoder here and the firmware already on the rover agree:

```
FF 01 01 01 00 68
FF 01 02 01 00 D5
FF 8C 01 04 01 22 47
FF BC 00 03 01 45 23
```

`send()` gives each message the next id, starting at 1.

## Build

Host checks, no board and no PlatformIO:

```sh
make test
```

Examples. Platforms stay pinned so a rebuild is comparable: Mega `atmelavr@5.3.0`, ESP32 `espressif32@9.0.0`.

```sh
pio run -d examples/mega2560_link
pio run -d examples/esp32_link
```

`make firmware` runs both. It expects `pio` at `~/.local/bin/pio` (`make firmware PIO=/path/to/pio` if yours is elsewhere).

Those commands, sketch plus Arduino core, measure:

| Board | Toolchain | Flash | RAM |
| --- | --- | --- | --- |
| Mega 2560 | atmelavr 5.3.0 | 6038 / 253952 bytes | 475 / 8192 bytes |
| ESP32 | espressif32 9.0.0 | 288141 / 1310720 bytes | 23352 / 327680 bytes |

Arduino IDE: copy or symlink this folder into `Arduino/libraries/RoverTransport`, then `#include <RoverLink.h>`.

PlatformIO, once this repo has a remote:

```ini
lib_deps =
    https://github.com/adampeirce1988/Rover-transport.git
```

The previous class split (`ArduinoStreamPort`, the link layer, the codec, `rover_transport_compat.h`) has been removed. [docs/MIGRATION.md](docs/MIGRATION.md) is the short note.
