#include "rover_transport_pins.h"

#include <stdio.h>

// Compiled with -DROVER_TRANSPORT_RX_PIN=16 -DROVER_TRANSPORT_TX_PIN=17.
// A second invocation of this file, with -DESP32 and flash pins, must fail
// the static_assert in rover_transport_pins.h.

int main() {
  if (ROVER_TRANSPORT_RX_PIN != 16 || ROVER_TRANSPORT_TX_PIN != 17) {
    printf("override macros did not replace the GPIO26/GPIO27 defaults\n");
    return 1;
  }
  if (!rover::esp32LinkPinsAllowed(ROVER_TRANSPORT_RX_PIN, ROVER_TRANSPORT_TX_PIN)) {
    printf("override pins were rejected\n");
    return 1;
  }
  printf("pin override macros accepted\n");
  return 0;
}
