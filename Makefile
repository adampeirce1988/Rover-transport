CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -Werror -I src
HOST_SRCS = src/rover_transport_codec.cpp src/rover_transport_link.cpp src/rover_transport_loopback.cpp test/test_transport.cpp
PIO ?= $(HOME)/.local/bin/pio

.PHONY: test firmware clean

build/test_transport: $(HOST_SRCS) src/rover_transport.h src/rover_transport_codec.h src/rover_transport_link.h src/rover_transport_loopback.h src/rover_transport_port.h src/rover_transport_types.h src/rover_transport_config.h src/rover_transport_board.h src/rover_transport_pins.h
	mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ $(HOST_SRCS)

build/test_pin_override: test/test_pin_override.cpp src/rover_transport_pins.h
	mkdir -p build
	$(CXX) $(CXXFLAGS) -DROVER_TRANSPORT_RX_PIN=16 -DROVER_TRANSPORT_TX_PIN=17 -o $@ test/test_pin_override.cpp

test: build/test_transport build/test_pin_override
	./build/test_transport
	./build/test_pin_override
	@if $(CXX) $(CXXFLAGS) -DESP32 -DROVER_TRANSPORT_RX_PIN=9 -DROVER_TRANSPORT_TX_PIN=10 -c -o /tmp/rover_flash_pins.o test/test_pin_override.cpp; then \
	  echo "GPIO9/GPIO10 were accepted"; exit 1; \
	else \
	  echo "GPIO6-11 override rejected at compile time"; \
	fi

firmware:
	$(PIO) run -d examples/mega2560_link
	$(PIO) run -d examples/esp32_link

clean:
	rm -rf build examples/mega2560_link/.pio examples/esp32_link/.pio
