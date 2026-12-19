# Chapter 15 labs — Microcontrollers and Embedded Programming

These labs build real firmware for an STM32F4 and run it in two places. The first is a
simulated board on your laptop (Renode), which every reader can use. The second is a real board,
if you have one.

The Python programs run in the `~/dt-venv` environment from Chapter 3, from the book's folder,
e.g. `python3 labs/ch15/timers/timer_calc.py`. Each one writes its tables to
`labs/ch15/results/`, and the chapter's figures are drawn from those tables.

## Tools (once, about 15 minutes, about 900 MB)

Both tools unpack into the book's `tools/` folder. Neither needs `sudo`, and neither touches
the rest of the system.

```bash
cd ~/DroneTech/tools && mkdir -p arm renode dl
# GNU Arm toolchain (compiler, linker, GDB): xPack build 15.2.1-1.1, linux-x64
wget -P dl https://github.com/xpack-dev-tools/arm-none-eabi-gcc-xpack/releases/download/v15.2.1-1.1/xpack-arm-none-eabi-gcc-15.2.1-1.1-linux-x64.tar.gz
tar -C arm -xzf dl/xpack-arm-none-eabi-gcc-15.2.1-1.1-linux-x64.tar.gz
# Renode 1.17.1, portable build (needs no .NET or Mono installed)
wget -P dl https://github.com/renode/renode/releases/download/v1.17.1/renode-1.17.1.linux-portable.tar.gz
tar -C renode -xzf dl/renode-1.17.1.linux-portable.tar.gz
rm -r dl          # the archives are no longer needed
```

`fw/Makefile` finds the compiler in `tools/arm/*/bin`, and `sim/run_bench.py` finds Renode in
`tools/renode/renode_*`. Renode keeps its settings and temporary files in
`tools/renode/home`. The first run downloads ST's register description (SVD) for the
STM32F4 from Antmicro's server and caches it there.

For the hardware part on Windows, also install STM32CubeProgrammer (it includes the ST-LINK
USB driver), a serial terminal (PuTTY or the one in VS Code), and PulseView (for the logic
analyser).

## Run order

Each step finishes in a few seconds, except step 2, which takes about a minute.

1. `make -C labs/ch15/fw` builds `fw/build/rd1_bench.elf`, `.bin`, `.map` and `.lst`. The
   default board is the STM32F4DISCOVERY, which is the board Renode simulates. For your own
   board, use `make -C labs/ch15/fw clean` and then `make -C labs/ch15/fw BOARD=nucleo_f446` or
   `make -C labs/ch15/fw BOARD=blackpill_f411` (see `fw/board.h`).
2. `sim/run_bench.py [--gdb]` is Lab 15.1, part 1. It builds the firmware, runs it in Renode for
   1.2 s of virtual time with the simulated ICM-42688-P on SPI1, and checks the results:
   WHO_AM_I, one sample per millisecond, no overruns, and DShot frames, checksums and compare
   values. `--gdb` also records a debugging session in `results/gdb_session.txt`.
3. `check/svd_check.py` compares 50 register addresses written by hand in `fw/regs.h`
   with ST's own SVD file (15.5).
4. `mcus/bench/run_bench.py` runs one attitude-update step on five cores in Renode and counts
   the instructions each one takes. The five are M0+, M4 and M4F, each with and without an
   FPU, and M7 with a double-precision FPU (15.2).
5. `timers/timer_calc.py` works out prescaler and auto-reload values for loop ticks, PWM and
   DShot on F4, F7 and H7, and UART baud-rate registers (15.3).
6. `adc/adc.py` covers the battery divider, the ADC's sampling time, and the 24 kHz ripple that
   aliases to 13 Hz (15.3).
7. `irq/latency.py` gives RD-1's interrupt priority plan, the Renode timeline converted to real
   SPI times, and the CPU load at 1, 4 and 8 kHz (15.4).
8. `dma/bandwidth.py` compares polling, interrupts and DMA for the IMU, the receiver and
   DShot (15.3).
9. `mem/memory_map.py` reads the ELF's section sizes and largest symbols, and prints the
   STM32F405 memory map (15.2).
10. `mcus/compare.py` makes the chip table, from the 8085 to the ESP32-S3, with the FPU
    benchmark times (15.8).

## The firmware (`fw/`)

| File | What it is |
|---|---|
| `regs.h` | Register structures and addresses, written by hand from RM0090 (checked by step 3) |
| `board.h` | Clocks, LED and crystal for the three boards |
| `stm32f4.ld` | Linker script: flash 1 MB, SRAM 128 KB, CCM 64 KB, and a stack check |
| `startup.c` | Vector table, `Reset_Handler`: copy `.data`, zero `.bss`, FPU on, `main()` |
| `icm42688.h` | The ICM-42688-P registers and scales used here |
| `dshot.c/.h` | DShot frame and checksum; the timer's compare values for four motors |
| `main.c` | Clock tree, UART with an interrupt-driven buffer, SPI + DMA reads at 1 kHz, filtering, DShot by TIM1 + DMA burst, and the timing report |
| `renode/` | The board description for Renode and a C# model of the ICM-42688-P |

There is no HAL and no library: every line that touches the hardware is in these files.

## What is real, what is simulated, what is assumed

- **Real:** the firmware itself. It is built by the same compiler a flight controller uses and
  runs as real Cortex-M4 machine code. The register addresses have been checked against ST's
  SVD. The DShot frames and checksums follow the DShot specification. The ICM-42688-P registers
  and scales come from TDK's datasheet (DS-000347).
- **Simulated:** the board and the sensor. Renode is *instruction-accurate*, not
  *cycle-accurate*. It runs 168 million instructions per virtual second, its SPI and UART move
  bytes instantly, and it does not model the DWT cycle counter (which reads 0) or the pins'
  waveforms. Its times are a guide: `irq/latency.py` converts them to a real chip's SPI time.
  The simulated IMU turns at 100 °/s × sin(2π · 1.5 Hz · t) about X and at 20 °/s about Z,
  feels 1 g on Z, sits at 30 °C, and adds the datasheet's noise.
- **Assumed:** the DMIPS figures in `mcus/compare.py` are the makers' published numbers. The
  interrupt entry times (12 cycles, 6 to tail-chain) come from Arm's documentation. The
  instruction counts in step 4 are *instructions*, not cycles: a division or a flash wait state
  costs more cycles than one instruction.

## Hardware version (Lab 15.1, part 2)

You need these, and they cost about ₹4,000–6,000 in all:

- an STM32 board: a NUCLEO-F446RE (ST-LINK built in), an STM32F4DISCOVERY, or a WeAct
  "Black Pill" STM32F411 with a separate ST-LINK V2 probe;
- an ICM-42688-P breakout board (3.3 V), and jumper wires;
- a USB-UART adapter at 3.3 V (not needed on the Nucleo, whose ST-LINK carries USART2 to the
  laptop as a COM port);
- an 8-channel 24 MHz logic analyser (the low-cost Saleae clones work with PulseView).

Wiring: SCK PA5, MISO PA6, MOSI PA7, CS PA4, and 3V3 and GND to the breakout. UART TX on PA2
at 115,200 baud. DShot appears on PA8–PA11. **Watch DShot only with the logic analyser. Never
connect ESCs and motors to this bench firmware.**

A 24 MHz analyser cannot follow a 10.5 MHz SPI clock: it needs at least four samples per
clock period. To capture the SPI reads, build with `make EXTRA=-DSPI_SLOW`, which divides by 64
(1.31 MHz). DShot600, with 40 samples per bit, can be captured at full speed.

Flash with `STM32_Programmer_CLI -c port=SWD -w labs/ch15/fw/build/rd1_bench.bin 0x08000000 -rst`.
You can also drag the `.bin` onto the Nucleo's USB drive. Expect the same report as in Renode.
The SPI read will take about 11.4 µs (10.5 MHz) instead of 0.5 µs, and the DWT cycle counter
will now count.

The Nucleo and Black Pill settings in `board.h` follow ST's reference manuals and compile
cleanly. Only the Discovery build has been run, and only in Renode. Check the first lines of
the report (clock, WHO_AM_I) before you trust anything else.
