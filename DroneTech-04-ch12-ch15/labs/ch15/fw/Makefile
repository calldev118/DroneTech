# Build the RD-1 bench firmware with the GNU Arm toolchain in tools/arm.
#   make            -> build/rd1_bench.elf, .bin, .map, .lst (STM32F4DISCOVERY)
#   make BOARD=nucleo_f446 | BOARD=blackpill_f411   (then make clean before switching)
#   make size       -> flash and RAM used
# The toolchain is xPack GNU Arm Embedded GCC (see labs/ch15/README.md).
ROOT   := $(abspath ../../..)
PREFIX ?= $(firstword $(wildcard $(ROOT)/tools/arm/*/bin))/arm-none-eabi-
CC      = $(PREFIX)gcc
OBJCOPY = $(PREFIX)objcopy
OBJDUMP = $(PREFIX)objdump
SIZE    = $(PREFIX)size

BOARD  ?= disco
B_DEF   = -DBOARD_$(shell echo $(BOARD) | tr a-z A-Z)
CPU     = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS  = $(CPU) -O2 -g3 -std=c11 -Wall -Wextra -Wno-override-init \
          -ffreestanding -ffunction-sections -fdata-sections $(B_DEF) $(EXTRA)
LDFLAGS = $(CPU) -nostdlib -T stm32f4.ld -Wl,--gc-sections \
          -Wl,-Map=build/rd1_bench.map -Wl,--print-memory-usage
SRC     = startup.c main.c dshot.c

all: build/rd1_bench.elf

build/rd1_bench.elf: $(SRC) regs.h icm42688.h dshot.h board.h stm32f4.ld Makefile
	@mkdir -p build
	$(CC) $(CFLAGS) $(SRC) $(LDFLAGS) -lgcc -o $@
	$(OBJCOPY) -O binary $@ build/rd1_bench.bin
	$(OBJDUMP) -d -S $@ > build/rd1_bench.lst

size: build/rd1_bench.elf
	$(SIZE) -A -d $<

clean:
	rm -rf build
.PHONY: all size clean
