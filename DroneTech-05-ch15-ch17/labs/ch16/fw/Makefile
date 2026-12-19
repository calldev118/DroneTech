# Build the RD-1 FreeRTOS bench (Lab 16.1) with the GNU Arm toolchain in tools/arm
# and the FreeRTOS kernel in tools/freertos (see labs/ch16/README.md).
#   make                                 flight skeleton -> build/flight/
#   make NAME=fault1 EXTRA=-DFAULT=1      nav task hangs at 1 s
#   make NAME=pf_sem EXTRA=-DPATHFINDER=1 Pathfinder replay, semaphore
#   make BOARD=nucleo_f446 | BOARD=blackpill_f411
ROOT   := $(abspath ../../..)
CH15   := ../../ch15/fw
RTOS   := $(firstword $(wildcard $(ROOT)/tools/freertos/FreeRTOS-Kernel*))
PREFIX ?= $(firstword $(wildcard $(ROOT)/tools/arm/*/bin))/arm-none-eabi-
CC      = $(PREFIX)gcc
OBJCOPY = $(PREFIX)objcopy
OBJDUMP = $(PREFIX)objdump
SIZE    = $(PREFIX)size

NAME   ?= flight
BOARD  ?= disco
OUT     = build/$(NAME)
B_DEF   = -DBOARD_$(shell echo $(BOARD) | tr a-z A-Z)
CPU     = -mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard
INC     = -I. -I$(CH15) -I$(RTOS)/include -I$(RTOS)/portable/GCC/ARM_CM4F
CFLAGS  = $(CPU) -O2 -g3 -std=c11 -Wall -Wextra -Wno-override-init \
          -ffreestanding -ffunction-sections -fdata-sections $(B_DEF) $(INC) $(EXTRA) \
          -fmacro-prefix-map=$(ROOT)/=
# (the prefix map keeps configASSERT's __FILE__ names relative to the book's folder, so the
#  flash size is the same wherever the folder is)
LDFLAGS = $(CPU) -nostdlib -T stm32f4_rtos.ld -Wl,--gc-sections \
          -Wl,-Map=$(OUT)/rd1_rtos.map -Wl,--print-memory-usage
APP     = startup.c mini_libc.c bsp.c rtos_common.c flight.c pathfinder.c main.c
KERNEL  = $(RTOS)/tasks.c $(RTOS)/queue.c $(RTOS)/list.c \
          $(RTOS)/portable/GCC/ARM_CM4F/port.c
HDR     = FreeRTOSConfig.h bsp.h rtos_common.h $(CH15)/regs.h $(CH15)/board.h

all: $(OUT)/rd1_rtos.elf

$(OUT)/rd1_rtos.elf: $(APP) $(HDR) stm32f4_rtos.ld Makefile
	@mkdir -p $(OUT)
	$(CC) $(CFLAGS) $(APP) $(KERNEL) $(LDFLAGS) -lgcc -o $@
	$(OBJCOPY) -O binary $@ $(OUT)/rd1_rtos.bin
	$(OBJDUMP) -d -S $@ > $(OUT)/rd1_rtos.lst

size: $(OUT)/rd1_rtos.elf
	$(SIZE) -A -d $<

clean:
	rm -rf build
.PHONY: all size clean
