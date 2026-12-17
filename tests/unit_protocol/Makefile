CC           ?= gcc
TEAM_CFLAGS  ?= -std=c11 -Wall -Wextra -Werror -Wpedantic -Wconversion -O2
GEN_CFLAGS   ?= -std=c11 -Wall -O2
INC          := -I../../firmware/common
COMMON_DIR   := ../../firmware/common
TARGET       := test_rover_protocol

TEAM_OBJS    := test_rover_protocol.o rover_crc8.o uart_bridge.o
GEN_OBJS     := minirover.o

.PHONY: all test clean

all: $(TARGET)

test_rover_protocol.o: test_rover_protocol.c $(COMMON_DIR)/rover_protocol.h $(COMMON_DIR)/minirover.h $(COMMON_DIR)/rover_crc8.h $(COMMON_DIR)/uart_bridge.h
	$(CC) $(TEAM_CFLAGS) $(INC) -c $< -o $@

rover_crc8.o: $(COMMON_DIR)/rover_crc8.c $(COMMON_DIR)/rover_crc8.h
	$(CC) $(TEAM_CFLAGS) $(INC) -c $< -o $@

uart_bridge.o: $(COMMON_DIR)/uart_bridge.c $(COMMON_DIR)/uart_bridge.h $(COMMON_DIR)/rover_crc8.h
	$(CC) $(TEAM_CFLAGS) $(INC) -c $< -o $@

minirover.o: $(COMMON_DIR)/minirover.c $(COMMON_DIR)/minirover.h
	$(CC) $(GEN_CFLAGS) $(INC) -c $< -o $@

$(TARGET): $(TEAM_OBJS) $(GEN_OBJS)
	$(CC) $^ -o $@

test: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TEAM_OBJS) $(GEN_OBJS) $(TARGET) $(TARGET).exe
