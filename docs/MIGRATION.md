# What changed

The old layered API is gone: `TransportLink`, `ArduinoStreamPort`, `rover_transport_compat.h`, and the `transport_*` function names.

Use `RoverLink`, described in the [README](../README.md).

```cpp
RoverLink rover(Serial1);
rover.begin();
rover.send(type, data, length);
rover.update();
```

The bytes on the wire are unchanged, so a board flashed with this library still talks to a board running the previous framer, as long as both ends use the same baud. The default baud is now 250000. Older rover firmware used 115200:

```cpp
RoverLinkConfig cfg;
cfg.baud = 115200;
rover.begin(cfg);
```

The software loopback and the transmit fault injector were part of the old self-test shim. They are not in this version.
