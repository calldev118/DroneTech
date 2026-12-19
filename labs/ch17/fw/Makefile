# RD-1 receiver driver (Lab 17.2).
#   make test                 host tests of crsf.c with AddressSanitizer + UBSan
#   make RC_MODE=2            receiver bench for Renode -> build/mode2/rx.elf
#   make cppcheck             MISRA C:2012 check of crsf.c (see labs/ch16/README.md)
# The board code (clocks, debug UART, loop timer) is Chapter 16's bsp.c.
ROOT   := $(abspath ../../..)
CH15   := ../../ch15/fw
CH16   := ../../ch16/fw
PREFIX ?= $(firstword $(wildcard $(ROOT)/tools/arm/*/bin))/arm-none-eabi-
CC      = $(PREFIX)gcc
OBJDUMP = $(PREFIX)objdump
OBJCOPY = $(PREFIX)objcopy
SIZE    = $(PREFIX)size
CPPCHECK ?= $(ROOT)/tools/cppcheck/run.sh

RC_MODE ?= 2
BOARD   ?= disco
OUT      = build/mode$(RC_MODE)
B_DEF    = -DBOARD_$(shell echo $(BOARD) | tr a-z A-Z)
CPU      = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
CFLAGS   = $(CPU) -O2 -g3 -std=c11 -Wall -Wextra -Wno-override-init -ffreestanding \
           -ffunction-sections \
           -fdata-sections $(B_DEF) -DRC_MODE=$(RC_MODE) -I. -I$(CH16) -I$(CH15)
LDFLAGS  = $(CPU) -nostdlib -T $(CH16)/stm32f4_rtos.ld -Wl,--gc-sections \
           -Wl,-Map=$(OUT)/rx.map -Wl,--print-memory-usage
SRC      = startup.c main.c crsf.c $(CH16)/bsp.c $(CH16)/mini_libc.c

all: $(OUT)/rx.elf

$(OUT)/rx.elf: $(SRC) crsf.h Makefile
	@mkdir -p $(OUT)
	$(CC) $(CFLAGS) $(SRC) $(LDFLAGS) -lgcc -o $@
	$(OBJDUMP) -d -S $@ > $(OUT)/rx.lst
	$(OBJCOPY) -O binary $@ $(OUT)/rx.bin

test_vectors.h: gen_vectors.py ../proto/rc.py ../proto/crc.py
	python3 gen_vectors.py

build/test_crsf: test_crsf.c crsf.c crsf.h test_vectors.h
	@mkdir -p build
	gcc -std=c11 -O1 -g -Wall -Wextra -Wconversion -Werror -fsanitize=address,undefined \
	    -fno-sanitize-recover=all test_crsf.c crsf.c -o $@

test: build/test_crsf
	./build/test_crsf

# 8.7 is suppressed: checked alone, crsf.c's callers are in other files
cppcheck:
	$(CPPCHECK) --addon=misra --enable=style --std=c99 --error-exitcode=1 \
	    --check-level=exhaustive --suppress=missingIncludeSystem --suppress=misra-c2012-8.7 crsf.c

size: $(OUT)/rx.elf
	$(SIZE) -A -d $<

clean:
	rm -rf build
.PHONY: all test cppcheck size clean
