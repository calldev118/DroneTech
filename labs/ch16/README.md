# Chapter 16 labs — Real-Time Firmware Architecture

Lab 16.1 runs a real RTOS, FreeRTOS, on the simulated STM32F407 board from Chapter 15. On it
run seven flight tasks at five rates. The lab measures every task's timing and checks it
against response-time analysis. Then it breaks the firmware twice on purpose (a hung task and a
divide by zero) to see the watchdog and the fault handler work. Last, it replays the Mars
Pathfinder priority inversion, first without and then with priority inheritance.

Lab 16.2 is ordinary C on the PC. It is a parameter store for flash that must survive a power
cut at any instant. It is tested with sanitizers, 1,300 simulated power cuts, GCC's static
analyser and a MISRA C checker.

The Python programs run in the `~/dt-venv` environment from Chapter 3, from the book's folder,
e.g. `python3 labs/ch16/rta/rta.py`. Each writes its tables to `labs/ch16/results/`, and the
chapter's figures are drawn from those tables.

## Tools (once, about 5 minutes, about 30 MB)

Lab 16.1 also needs the Arm compiler and Renode from Chapter 15 (`labs/ch15/README.md`).

```bash
cd ~/DroneTech/tools && mkdir -p freertos dl
# FreeRTOS kernel V11.3.3 (MIT licence), from the FreeRTOS GitHub releases page
wget -P dl https://github.com/FreeRTOS/FreeRTOS-Kernel/releases/download/V11.3.3/FreeRTOS-KernelV11.3.3.zip
sha256sum dl/FreeRTOS-KernelV11.3.3.zip
#   dd728be9ecfdcea4121b89ed015dff77eb0d3fa8ce2bff4b660da748b298990f
unzip -q -d freertos dl/FreeRTOS-KernelV11.3.3.zip
rm -r dl
```

`fw/Makefile` finds the kernel in `tools/freertos/FreeRTOS-Kernel*`. It compiles four of its
files (`tasks.c`, `queue.c`, `list.c`, and the Cortex-M4F port `portable/GCC/ARM_CM4F/port.c`)
and uses no heap file at all: every task, queue and mutex is created statically.

For Lab 16.2 you need `gcc` (with its sanitizers, standard on Ubuntu in WSL) and cppcheck:

- On your laptop: `sudo apt install cppcheck`.
- Without `sudo`, as the book's copy was made: unpack Debian's package into `tools/cppcheck/root`
  with `apt-get download cppcheck libtinyxml2-11` and `dpkg -x <file>.deb root`. Then use
  `tools/cppcheck/run.sh`, which sets the library path.

The book used cppcheck 2.17.1. An older version (Ubuntu 24.04 has 2.13) may number or word a
few findings differently. If you use the system's cppcheck, run
`make cppcheck CPPCHECK=cppcheck`.

## Run order

1. `python3 labs/ch16/sim/run_rtos.py` is Lab 16.1, part 1. It takes about three minutes. It
   builds five versions of the firmware and runs each in Renode, then checks the results:

   | Build | Made with | Runs for | What it shows |
   |---|---|---|---|
   | `flight` | `make` | 2.4 s | seven tasks, timing table, kernel trace, 2,000 rate-loop samples |
   | `fault1` | `make NAME=fault1 EXTRA=-DFAULT=1` | 1.4 s | nav hangs waiting for the barometer: the watchdog resets |
   | `fault2` | `make NAME=fault2 EXTRA=-DFAULT=2` | 1.4 s | telem divides by zero: HardFault, black box, reset |
   | `pf_sem` | `make NAME=pf_sem EXTRA=-DPATHFINDER=1` | 0.45 s | Pathfinder's bug: a semaphore without inheritance |
   | `pf_mutex` | `make NAME=pf_mutex EXTRA=-DPATHFINDER=2` | 0.45 s | the fix: a mutex with priority inheritance |

   Give build names to run only some of them, e.g. `run_rtos.py flight pf_sem`. Each run saves
   its UART output as `results/<build>_uart.txt`. For `fault2` it also turns the fault's PC into
   a file and line with `arm-none-eabi-addr2line`.
2. `python3 labs/ch16/rta/rta.py` measures every task's longest run time C from the trace of step
   1. It works out the utilisation and response-time analysis (16.1), compares each result with
   the measured response, and tries the "what ifs": 2, 4 and 8 kHz rate loops, and telemetry
   placed at the top priority.
3. `python3 labs/ch16/sched/sched_sim.py` compares a super-loop, a cooperative scheduler and a
   preemptive RTOS on the same four jobs, with 1 µs steps over 200 ms (16.2).
4. `make -C labs/ch16/params test | tee labs/ch16/results/param_test.txt` is Lab 16.2. It runs
   the unit tests, 5,000 saves through compaction, and the power-cut torture, all with
   AddressSanitizer and UBSan.
5. `make -C labs/ch16/params analyze` runs GCC's `-fanalyzer`, which should print nothing.
   `make -C labs/ch16/params cppcheck` runs the MISRA C:2012 check and should report only
   rule 21.15 (see "MISRA deviations" below).
6. `python3 labs/ch16/params/storage.py` works out flash endurance (how many saves before wear-out),
   and RD-1's logging bandwidth on SPI flash and on a microSD card (16.7).

## The firmware (`fw/`)

The register file `regs.h` and the board file `board.h` are Chapter 15's, used from `../../ch15/fw`.

| File | What it is |
|---|---|
| `FreeRTOSConfig.h` | 1 kHz tick, preemption, 8 priorities, static memory only, mutexes, run-time stats from TIM5, stack check 2, the trace hooks |
| `startup.c` | Ch 15's vector table, plus SVC, PendSV, SysTick, and a HardFault handler that finds the faulting task's stack frame |
| `stm32f4_rtos.ld` | Ch 15's linker script, plus a `.noinit` section that a reset does not clear (the black box) |
| `bsp.c/.h` | The driver layer: clock, TIM5 stopwatch, TIM2 loop timer, UART ring buffer, independent watchdog (IWDG), reset, black box |
| `mini_libc.c` | `memcpy` and `memset`, because the build links no C library |
| `rtos_common.c/.h` | Task creation from a static stack pool, job timing, the kernel trace, the fault recorder, the reports |
| `flight.c` | RD-1's seven tasks, their mailboxes, queue and SPI mutex, the health monitor, and the two fault injections |
| `pathfinder.c` | Pathfinder's four tasks, scaled down to a 20 ms cycle |
| `main.c` | Start-up: clock, UART, calibrate, boot report, create the tasks, start the scheduler |
| `renode/rd1_rtos.repl` | Ch 15's board, plus flash mirrored at address 0 so that the board can boot again after a reset |

## What is real, what is simulated, what is assumed

- **Real:** the RTOS and the firmware. The FreeRTOS kernel is the released V11.3.3, unchanged,
  with its own Cortex-M4F port, and it runs as real machine code. The watchdog and reset
  registers follow ST's RM0090. The parameter store runs real C, and its flash rules are NOR
  flash's: erase sets every bit to 1, and programming can only clear bits.
- **Simulated:** the board and time. Renode is instruction-accurate: it runs 168 million
  instructions per virtual second, and its peripherals respond instantly. So the times are a
  model's times. A real F405 will be a little slower, because of flash wait states and slower
  buses. The "work" in each task is a calibrated busy loop (`work_us`), not real control code.
  Renode's IWDG resets the chip as a real one does, and RAM survives that reset in both. But
  Renode does not set the reset-cause flags in `RCC_CSR` (they always read as power-on). So
  the black box in `.noinit`, not `RCC_CSR`, tells the next boot what happened. On a real board
  both will agree. In Lab 16.2 the flash and the power cuts are simulated in RAM: a cut can
  land after any byte of a program operation or part-way through an erase.
- **Assumed:** the IWDG's clock, the LSI, is taken as its typical 32 kHz. The datasheet allows
  17–47 kHz, so the 100 ms timeout is really 68–188 ms (Worked example 16.8). Flash endurance
  is ST's 10,000 cycles per sector. The log rates in `storage.py` come from ArduPilot's
  default log messages at RD-1's rates.

## MISRA deviations (Lab 16.2)

`results/misra_before.txt` is cppcheck's report on the first draft of `param_store.c`: 35
findings of 11 rules. `results/misra_after.txt` is the report on the final version. Two rules
are left, each with a written reason:

- **21.15** (3 findings): `memcpy` copies bytes from flash into a header or record structure.
  The types differ on purpose. A cast to a structure pointer instead would break rule 11.3
  and could make an unaligned access. Reason: byte copy into a local; the CRC and the size are
  checked before the value is used.
- **8.7** (suppressed): cppcheck checks one file at a time, so it sees functions that the test
  program calls from another file as "used only here". This is a false positive of checking one
  file alone.

## Hardware version (Lab 16.1, part 2)

Use the board and wiring from Lab 15.1 (`labs/ch15/README.md`), and add nothing else. Build
with `make -C labs/ch16/fw BOARD=nucleo_f446` (or `blackpill_f411`), and flash
`fw/build/flight/rd1_rtos.bin` as in Chapter 15.

- The timing report arrives on the UART at 115,200 baud. Expect the same task table. Response
  times will be a few per cent longer, because of flash wait states.
- To see the tasks on a logic analyser, set a spare pin high at `job_begin` and low at
  `job_end` for the task you want, then look at its period and jitter in PulseView.
- The fault builds work the same way. On a real chip `RCC_CSR` also reports the watchdog (IWDG
  flag) on the next boot.
- **Never run these builds with ESCs or propellers connected.** The fault builds reset the chip
  on purpose.

Only the Discovery build has been run, and only in Renode.
