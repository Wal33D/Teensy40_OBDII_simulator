# Host tests for the protocol code. Nothing here builds or flashes firmware.
#
#   make test          build and run every test
#   make test T=mode_03   run only the tests whose name contains "mode_03"
#
# The firmware sources are compiled as they are with the host C++ compiler
# (clang++ on a Mac) against small fakes of the Arduino, Bounce and FlexCAN_T4
# calls in test/fake. No Teensy toolchain and no downloads are needed.

HOST_CXX      ?= clang++
HOST_CXXFLAGS ?= -std=c++17 -g -Wall

TEST_BUILD := build/host-test
TEST_BIN   := $(TEST_BUILD)/protocol_tests

FIRMWARE_SRC := ecu_sim.cpp mode_registry.cpp
TEST_SRC     := $(wildcard test/*.cpp)
TEST_DEPS    := $(wildcard *.h modes/*.cpp test/*.h test/fake/*.h)

.PHONY: test clean-test

test: $(TEST_BIN)
	HOST_CXX="$(HOST_CXX)" $(TEST_BIN) $(T)

$(TEST_BIN): $(FIRMWARE_SRC) $(TEST_SRC) $(TEST_DEPS) Makefile
	@mkdir -p $(TEST_BUILD)
	$(HOST_CXX) $(HOST_CXXFLAGS) -Itest/fake $(FIRMWARE_SRC) $(TEST_SRC) -o $@

clean-test:
	rm -rf $(TEST_BUILD)
