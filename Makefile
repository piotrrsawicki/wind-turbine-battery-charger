# AVR Wind Turbine Lead-Acid Battery Charge Regulator
# Usage: make [target] [MCU=attiny45] [PROGRAMMER=usbasp] [BITCLOCK=200]

.DEFAULT_GOAL := all
.DELETE_ON_ERROR:

# --- Project & Target Configuration ---
TARGET      := regulator
SRCS        := regulator.c
BUILD_DIR   := build

MCU         ?= attiny45
AVRDUDE_MCU ?= t45
F_CPU       ?= 1000000UL

# --- Programmer & Fuse Configuration ---
PROGRAMMER   ?= usbasp
BITCLOCK     ?= 200
AVRDUDE_PORT ?=

# ATtiny45 fuses:
#   LFUSE = 0x62 : 8 MHz internal RC / 8 (CKDIV8 = 0) -> 1 MHz
#   HFUSE = 0xdc : BODLEVEL = 100 (4.1-4.5 V brown-out detection), SPIEN = 0
LFUSE ?= 0x62
HFUSE ?= 0xdc

# --- Toolchain ---
CC       := avr-gcc
OBJCOPY  := avr-objcopy
OBJDUMP  := avr-objdump
SIZE     := avr-size
AVRDUDE  := avrdude
HOST_CC  := gcc

# --- Compiler & Linker Flags ---
CFLAGS := \
	-std=gnu99 \
	-mmcu=$(MCU) \
	-DF_CPU=$(F_CPU) \
	-Os -g -flto \
	-ffreestanding \
	-funsigned-char \
	-funsigned-bitfields \
	-fpack-struct \
	-fshort-enums \
	-ffunction-sections \
	-fdata-sections \
	-Wall -Wextra -pedantic -Wstrict-prototypes -Wundef -Werror \
	-MMD -MP

LDFLAGS := \
	-mmcu=$(MCU) \
	-Os -flto \
	-Wl,--relax,--gc-sections

AVRDUDE_FLAGS := -p $(AVRDUDE_MCU) -c $(PROGRAMMER) -B $(BITCLOCK)
ifneq ($(strip $(AVRDUDE_PORT)),)
	AVRDUDE_FLAGS += -P $(AVRDUDE_PORT)
endif

# --- Build Artifacts ---
OBJS     := $(patsubst %.c,$(BUILD_DIR)/%.o,$(SRCS))
DEPS     := $(OBJS:.o=.d)
ELF      := $(BUILD_DIR)/$(TARGET).elf
HEX      := $(BUILD_DIR)/$(TARGET).hex
LSS      := $(BUILD_DIR)/$(TARGET).lss
TEST_BIN := $(BUILD_DIR)/test
SIM_BIN  := $(BUILD_DIR)/sim_regulator
SIM_INC  ?= /usr/include/simavr
SIM_ARGS ?=

.PHONY: all size disasm test sim flash upload fuses read-fuses clean help

# --- Build Targets ---
all: $(HEX) size

$(BUILD_DIR):
	mkdir -p $@

$(BUILD_DIR)/%.o: %.c | $(BUILD_DIR)
	$(CC) $(CFLAGS) -c $< -o $@

$(ELF): $(OBJS)
	$(CC) $(LDFLAGS) $^ -o $@

$(HEX): $(ELF)
	$(OBJCOPY) -O ihex -R .eeprom $< $@

size: $(ELF)
	$(SIZE) --mcu=$(MCU) -C $<

disasm: $(LSS)

$(LSS): $(ELF)
	$(OBJDUMP) -h -S $< > $@

# --- Host Utility ---
$(TEST_BIN): test.c | $(BUILD_DIR)
	$(HOST_CC) -std=c99 -Wall -Wextra -Werror $< -o $@

test: $(TEST_BIN)
	./$<

# --- simavr Firmware Simulation ---
$(SIM_BIN): sim/sim_regulator.c | $(BUILD_DIR)
	$(HOST_CC) -std=c99 -O2 -Wall -Wextra -Werror -I$(SIM_INC) $< -o $@ -lsimavr -lm

sim: $(ELF) $(SIM_BIN)
	./$(SIM_BIN) --elf $(ELF) $(SIM_ARGS)

# --- Programming Targets ---
flash: $(HEX)
	$(AVRDUDE) $(AVRDUDE_FLAGS) -U flash:w:$<:i

upload: flash

fuses:
	$(AVRDUDE) $(AVRDUDE_FLAGS) -U lfuse:w:$(LFUSE):m -U hfuse:w:$(HFUSE):m

read-fuses:
	$(AVRDUDE) $(AVRDUDE_FLAGS) -U lfuse:r:-:h -U hfuse:r:-:h -U efuse:r:-:h

# --- Maintenance ---
clean:
	rm -rf $(BUILD_DIR)

help:
	@printf "Targets:\n"
	@printf "  all         Build firmware (%s) and print memory usage (default)\n" "$(HEX)"
	@printf "  flash       Build and flash firmware to %s (alias: upload)\n" "$(MCU)"
	@printf "  fuses       Program LFUSE (%s) and HFUSE (%s)\n" "$(LFUSE)" "$(HFUSE)"
	@printf "  read-fuses  Read current MCU fuses\n"
	@printf "  size        Show Flash and SRAM usage\n"
	@printf "  disasm      Generate disassembly listing (%s)\n" "$(LSS)"
	@printf "  test        Build and run host ADC threshold checker (test.c)\n"
	@printf "  sim         Build firmware & run simavr testbench (pass SIM_ARGS=... to customize)\n"
	@printf "  clean       Remove %s/\n" "$(BUILD_DIR)"
	@printf "\nOverridable variables:\n"
	@printf "  MCU=%s AVRDUDE_MCU=%s F_CPU=%s\n" "$(MCU)" "$(AVRDUDE_MCU)" "$(F_CPU)"
	@printf "  PROGRAMMER=%s BITCLOCK=%s AVRDUDE_PORT=<port>\n" "$(PROGRAMMER)" "$(BITCLOCK)"
	@printf "  LFUSE=%s HFUSE=%s\n" "$(LFUSE)" "$(HFUSE)"

-include $(DEPS)
