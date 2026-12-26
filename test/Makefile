# Host tests for the brake algorithm. No ESP32, no toolchain, no hardware:
#
#     make -C test
#
# This works because Kinematics/Json/Settings deliberately include no Arduino
# headers. If a future edit adds one, THIS BUILD IS WHERE YOU FIND OUT -- which
# is the point. Keep it that way: anything needing Arduino belongs in the .ino
# or behind the #ifdef ARDUINO in ImuSensor.cpp.

CXX      ?= c++
CXXFLAGS ?= -std=c++17 -O1 -g -Wall -Wextra -Wshadow -Wno-unused-parameter
SRC       = ../Kinematics.cpp ../Json.cpp ../Settings.cpp test_main.cpp
BIN       = run_tests

.PHONY: test clean
test: $(BIN)
	cmp ../LampProtocol.h ../lamp/remlicht_lamp/LampProtocol.h
	./$(BIN)

$(BIN): $(SRC) ../Kinematics.h ../Json.h ../Settings.h ../Vec3.h ../ImuSensor.h
	$(CXX) $(CXXFLAGS) -o $@ $(SRC) -lm

clean:
	rm -rf $(BIN) $(BIN).dSYM
