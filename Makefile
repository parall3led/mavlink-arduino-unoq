# Top-level build for the host tooling + tests.
# The Zephyr sketch builds with arduino-cli — see README.

CXX      ?= c++
CXXFLAGS ?= -std=c++17 -O2 -Wall -Wextra -Wpedantic -Iinclude

BIN_DIR    := build
HOST_BIN   := $(BIN_DIR)/mavlink_ping
TEST_BIN   := $(BIN_DIR)/test_mavlink_v2

HOST_SRC   := mavlink_ping_host.cpp
TEST_SRC   := tests/test_mavlink_v2.cpp
HEADER     := include/mavlink_v2.hpp

.PHONY: all test clean
all: $(HOST_BIN) $(TEST_BIN)

$(BIN_DIR):
	mkdir -p $@

$(HOST_BIN): $(HOST_SRC) $(HEADER) | $(BIN_DIR)
	$(CXX) $(CXXFLAGS) -pthread -o $@ $(HOST_SRC)

$(TEST_BIN): $(TEST_SRC) $(HEADER) | $(BIN_DIR)
	$(CXX) $(CXXFLAGS) -o $@ $(TEST_SRC)

test: $(TEST_BIN)
	./$(TEST_BIN)

clean:
	rm -rf $(BIN_DIR)
