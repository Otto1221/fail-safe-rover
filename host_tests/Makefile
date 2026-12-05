# Host tests: compile the board's pure-C modules on the laptop and test them.
# Usage:  make -C host_tests        (builds and runs everything)
CC      ?= cc
COMMON  := ../source/common
ROVER   := ../source/rover
CFLAGS  := -std=c99 -Wall -Wextra -Werror -g -I$(COMMON) -fsanitize=address,undefined
BUILD   := build

.PHONY: test clean
test: $(BUILD)/test_protocol $(BUILD)/test_ring_buffer $(BUILD)/test_safety
	./$(BUILD)/test_protocol
	./$(BUILD)/test_ring_buffer
	./$(BUILD)/test_safety

$(BUILD)/test_protocol: test_protocol.c $(COMMON)/protocol.c $(COMMON)/crc16.c $(COMMON)/protocol.h $(COMMON)/crc16.h | $(BUILD)
	$(CC) $(CFLAGS) -o $@ test_protocol.c $(COMMON)/protocol.c $(COMMON)/crc16.c

$(BUILD)/test_ring_buffer: test_ring_buffer.c $(COMMON)/ring_buffer.c $(COMMON)/ring_buffer.h | $(BUILD)
	$(CC) $(CFLAGS) -o $@ test_ring_buffer.c $(COMMON)/ring_buffer.c

# safety.c runs against fake link/servo/uart functions defined in test_safety.c.
$(BUILD)/test_safety: test_safety.c $(ROVER)/safety.c $(ROVER)/safety.h $(ROVER)/link.h $(ROVER)/servo.h $(ROVER)/ultrasonic.h $(COMMON)/fault.c $(COMMON)/fault.h $(COMMON)/config.h $(COMMON)/protocol.h | $(BUILD)
	$(CC) $(CFLAGS) -o $@ test_safety.c $(ROVER)/safety.c $(COMMON)/fault.c

$(BUILD):
	mkdir -p $(BUILD)

clean:
	rm -rf $(BUILD)
