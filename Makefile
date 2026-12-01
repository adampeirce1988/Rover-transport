CXX ?= g++
CXXFLAGS ?= -std=c++17 -Wall -Wextra -Werror -I src
HOST_SRCS = src/rover_transport_codec.cpp src/rover_transport_link.cpp src/rover_transport_loopback.cpp test/test_transport.cpp
PIO ?= $(HOME)/.local/bin/pio

.PHONY: test firmware clean

build/test_transport: $(HOST_SRCS) src/rover_transport.h src/rover_transport_codec.h src/rover_transport_link.h src/rover_transport_loopback.h src/rover_transport_port.h src/rover_transport_types.h src/rover_transport_config.h src/rover_transport_board.h
	mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ $(HOST_SRCS)

test: build/test_transport
	./build/test_transport

firmware:
	$(PIO) run -d examples/mega2560_link
	$(PIO) run -d examples/esp32_link

clean:
	rm -rf build examples/mega2560_link/.pio examples/esp32_link/.pio
