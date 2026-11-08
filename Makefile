TARGET   = quad
BUILD    = build
PREFIX  ?= arm-none-eabi-

CC      = $(PREFIX)gcc
OBJCOPY = $(PREFIX)objcopy
SIZE    = $(PREFIX)size

SRCS = $(wildcard src/*.c)
OBJS = $(SRCS:src/%.c=$(BUILD)/%.o)

ARCH    = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS  = $(ARCH) -O2 -g -std=c11 -Wall -Wextra -Wdouble-promotion \
          -ffunction-sections -fdata-sections \
          -DSTM32F411xE -Isrc -Ilib/cmsis/core -Ilib/cmsis/device
LDFLAGS = $(ARCH) -T stm32f411ce.ld -nostartfiles -Wl,--gc-sections \
          --specs=nano.specs --specs=nosys.specs -Wl,-Map=$(BUILD)/$(TARGET).map
LIBS    = -lm

all: $(BUILD)/$(TARGET).bin

$(BUILD)/%.o: src/%.c | $(BUILD)
	$(CC) $(CFLAGS) -MMD -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS)
	$(CC) $(LDFLAGS) $^ $(LIBS) -o $@
	$(SIZE) $@

$(BUILD)/$(TARGET).bin: $(BUILD)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD):
	mkdir -p $@

# ST-Link
flash: $(BUILD)/$(TARGET).bin
	st-flash --reset write $< 0x08000000

# USB DFU (hold BOOT0, tap NRST)
dfu: $(BUILD)/$(TARGET).bin
	dfu-util -a 0 -s 0x08000000:leave -D $<

# Host tests, plain gcc on the PC
HOST_CC   ?= cc
HOST_SRCS  = src/pid.c src/mixer.c src/ppm.c src/attitude.c src/control.c
HOST_FLAGS = -O2 -Wall -Wextra -Isrc -Itests

test: | $(BUILD)
	$(HOST_CC) $(HOST_FLAGS) tests/unit_tests.c $(HOST_SRCS) -lm -o $(BUILD)/unit_tests
	$(HOST_CC) $(HOST_FLAGS) tests/flight_sim.c $(HOST_SRCS) -lm -o $(BUILD)/flight_sim
	./$(BUILD)/unit_tests
	./$(BUILD)/flight_sim

clean:
	rm -rf $(BUILD)

-include $(OBJS:.o=.d)

.PHONY: all flash dfu test clean
