CC      ?= gcc
CFLAGS  := -std=c99 -Wall -Wextra -Werror -O2 \
           -I../../firmware/common \
           -I../../firmware/stm32h7_supervisor/Core/Inc
TARGET  := test_h7_supervisor
SRCS    := test_h7_supervisor.c \
           ../../firmware/stm32h7_supervisor/Core/Src/h7_supervisor_sf.c \
           ../../firmware/common/minirover.c \
           ../../firmware/common/rover_crc8.c

.PHONY: all test clean

all: $(TARGET)

$(TARGET): $(SRCS)
	$(CC) $(CFLAGS) $(SRCS) -o $@

test: $(TARGET)
	./$(TARGET)

clean:
	rm -f $(TARGET) $(TARGET).exe
