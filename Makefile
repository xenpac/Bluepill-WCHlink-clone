# Tool names
PREFIX  := arm-none-eabi-
CC      := $(PREFIX)gcc
OBJCOPY := $(PREFIX)objcopy
SIZE    := $(PREFIX)size
OPENOCD := openocd

# Selectable output name & build mode
# Examples:
#   make                                -> build/main.hex (Release -O2 -flto)
#   make TARGET_NAME=wchlink_clone      -> build/wchlink_clone.hex
#   make TARGET_NAME=wchlink_clone DEBUG=1 -> build/wchlink_clone.hex (Debug -Og -ggdb3)
TARGET_NAME ?= main
DEBUG       ?= 0

# Directories & files
SRC_DIR   := src
INC_DIR   := include
BUILD_DIR := build
TARGET    := $(BUILD_DIR)/$(TARGET_NAME)
LD_SCRIPT := stm32_flash_f103_128k.ld

SRCS := \
	vectors.c \
	boot.c \
	clock.c \
	gpio2.c \
	printf.c \
	usb.c \
	main.c \
	swio.c

OBJS := $(addprefix $(BUILD_DIR)/,$(SRCS:.c=.o))
DEPS := $(OBJS:.o=.d)

# Compiler & linker flags
ARCH_FLAGS := -mthumb -mcpu=cortex-m3
DEP_FLAGS  := -MMD -MP
# WARN_FLAGS := -Wall -Wextra -Wdouble-promotion -Wundef

ifeq ($(DEBUG), 1)
    OPT_FLAGS   := -Og -ffunction-sections -fdata-sections
    DEBUG_FLAGS := -ggdb3
else
    OPT_FLAGS   := -O2 -flto -fuse-linker-plugin -ffunction-sections -fdata-sections
    DEBUG_FLAGS := -DNDEBUG
endif

CFLAGS  := -std=gnu99 $(ARCH_FLAGS) $(OPT_FLAGS) $(DEP_FLAGS) $(WARN_FLAGS) $(DEBUG_FLAGS) -I$(INC_DIR) -I.
LDFLAGS := -nostartfiles -static $(ARCH_FLAGS) $(OPT_FLAGS) --specs=nano.specs \
           -Wl,--gc-sections,-Map=$(TARGET).map,--cref -T$(LD_SCRIPT)

LDLIBS  := -lnosys

.DEFAULT_GOAL := all

.PHONY: all clean flash erase debug

all: $(TARGET).hex $(TARGET).bin

# Rule 1: Compile .c files located in src/
$(BUILD_DIR)/%.o: $(SRC_DIR)/%.c Makefile | $(BUILD_DIR)
	$(CC) -c -o $@ $(CFLAGS) $<

# Rule 2: Compile .c files located in the root directory (e.g. main.c)
$(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) -c -o $@ $(CFLAGS) $<

# Link -> build/<TARGET_NAME>.elf
$(TARGET).elf: $(OBJS) $(LD_SCRIPT)
	$(CC) -o $@ $(OBJS) $(LDFLAGS) $(LDLIBS)

# Convert -> build/<TARGET_NAME>.hex & build/<TARGET_NAME>.bin
$(TARGET).hex: $(TARGET).elf
	$(SIZE) $<
	$(OBJCOPY) -O ihex --set-start 0x08000000 $< $@

$(TARGET).bin: $(TARGET).elf
	$(OBJCOPY) -O binary $< $@

# Create build directory if missing
$(BUILD_DIR):
ifeq ($(OS),Windows_NT)
	@if not exist $(BUILD_DIR) mkdir $(BUILD_DIR)
else
	@mkdir -p $(BUILD_DIR)
endif

flash: $(TARGET).hex
	$(OPENOCD) -f interface/cmsis-dap.cfg -f target/stm32f1x.cfg \
		-c "program $< verify reset exit"

erase:
	$(OPENOCD) -f interface/cmsis-dap.cfg -f target/stm32f1x.cfg \
		-c "init; reset halt; flash erase_sector 0 0 last; exit"

debug: $(TARGET).elf
	st-util &
	$(PREFIX)gdb $<
	killall st-util

clean:
ifeq ($(OS),Windows_NT)
	@if exist $(BUILD_DIR) rmdir /s /q $(BUILD_DIR)
else
	@rm -rf $(BUILD_DIR)
endif

-include $(DEPS)
