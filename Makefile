# Bare-metal build for the STM32F401xC
#
#   make             build build/$(TARGET).elf, .hex and .bin
#   make flash       build, then flash with an ST-Link
#   make flash-dfu   build, then flash over USB (board in bootloader mode)
#   make clean       delete the build folder

TARGET  := orientation-tracker
BUILD   := build

PREFIX     ?= arm-none-eabi-
CC         := $(PREFIX)gcc
OBJCOPY    := $(PREFIX)objcopy
SIZE       := $(PREFIX)size
PROGRAMMER ?= STM32_Programmer_CLI

# Every .c file in these folders is compiled, so new drivers are found automatically
SRCS    := $(sort $(shell find APP HAL MCAL STARTUP -name '*.c'))
OBJS    := $(SRCS:%.c=$(BUILD)/%.o)
LDFILE  := STARTUP/stm32f401xc.ld

CPU     := -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
OPT     ?= -O2
CFLAGS  := $(CPU) $(OPT) -g3 -std=gnu11 -Wall -ffunction-sections -fdata-sections
LDFLAGS := $(CPU) -T$(LDFILE) -nostartfiles --specs=nano.specs --specs=nosys.specs \
           -Wl,--gc-sections -Wl,-Map=$(BUILD)/$(TARGET).map -Wl,--no-warn-rwx-segments

.PHONY: all flash flash-dfu clean

all: $(BUILD)/$(TARGET).hex $(BUILD)/$(TARGET).bin $(BUILD)/compile_commands.json
	@$(SIZE) $(BUILD)/$(TARGET).elf

$(BUILD)/%.o: %.c Makefile
	@mkdir -p $(@D)
	@echo "CC  $<"
	@$(CC) $(CFLAGS) -MMD -MP -c $< -o $@

$(BUILD)/$(TARGET).elf: $(OBJS) $(LDFILE)
	@echo "LD  $@"
	@$(CC) $(LDFLAGS) $(OBJS) -lm -o $@

$(BUILD)/%.hex: $(BUILD)/%.elf
	@$(OBJCOPY) -O ihex $< $@

$(BUILD)/%.bin: $(BUILD)/%.elf
	@$(OBJCOPY) -O binary $< $@

# Tells the editor how each file is compiled, for completion and error checking
$(BUILD)/compile_commands.json: Makefile $(SRCS)
	@mkdir -p $(@D)
	@{ echo '['; sep=''; for f in $(SRCS); do \
	  printf '%s{"directory":"%s","file":"%s","command":"%s %s -c %s"}' \
	    "$$sep" '$(CURDIR)' "$$f" "$$(command -v $(CC))" '$(CFLAGS)' "$$f"; sep=$$(printf ',\n.'); sep=$${sep%.}; \
	done; echo; echo ']'; } > $@

flash: all
	$(PROGRAMMER) -c port=SWD mode=UR -w $(BUILD)/$(TARGET).hex -v -rst

flash-dfu: all
	$(PROGRAMMER) -c port=USB1 -w $(BUILD)/$(TARGET).hex -v -g 0x08000000

clean:
	rm -rf $(BUILD)

-include $(OBJS:.o=.d)
