# Host checks need no board and no PlatformIO. Firmware examples do.
CXX ?= g++
CXXFLAGS ?= -std=c++11 -Wall -Wextra -Werror -I src -I test/host
PIO ?= $(HOME)/.local/bin/pio

.PHONY: test firmware clean

build/test_rover_link: src/RoverLink.cpp src/RoverLink.h test/test_rover_link.cpp test/host/Arduino.h
	mkdir -p build
	$(CXX) $(CXXFLAGS) -o $@ src/RoverLink.cpp test/test_rover_link.cpp

build/test_pins_esp32: src/RoverLink.cpp src/RoverLink.h test/test_pins_esp32.cpp test/host/Arduino.h
	mkdir -p build
	$(CXX) $(CXXFLAGS) -DESP32 -o $@ src/RoverLink.cpp test/test_pins_esp32.cpp

test: build/test_rover_link build/test_pins_esp32
	./build/test_rover_link
	./build/test_pins_esp32

firmware:
	$(PIO) run -d examples/mega2560_link
	$(PIO) run -d examples/esp32_link

clean:
	rm -rf build examples/mega2560_link/.pio examples/esp32_link/.pio
