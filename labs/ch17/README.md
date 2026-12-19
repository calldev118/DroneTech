# Chapter 17 labs — Communication Buses and Drone Protocols

Lab 17.1 is the logic-analyser lab. A program writes what a real 24 MHz, 8-channel USB logic
analyser would record on a receiver's signal wire: six SBUS frames and fifteen CRSF frames,
with faults put in on purpose. A decoder written for the book then decodes the recording in
three layers (UART characters, frames, channel values), the same way PulseView's decoder stack
works. The recording is a standard VCD file, so PulseView can open it too.

Lab 17.2 is RD-1's receiver driver: a CRSF parser in C99. It is tested on the PC with
sanitizers and 700,000 corrupted frames, then runs on the simulated STM32F407 (Renode, from
Chapter 15) in three designs, from "poll every 10 ms" to "parse in the interrupt".

Smaller programs check the book's own protocol code against the real libraries (pymavlink,
dronecan, pynmeagps, pyubx2), record real MAVLink traffic from ArduCopter SITL, and work out
the time and bus budgets of Section 17.4.

The Python programs run in the `~/dt-venv` environment from Chapter 3, from the book's folder,
e.g. `python3 labs/ch17/logic/capture.py`. Each writes its results to `labs/ch17/results/`,
and the chapter's figures are drawn from those files.

## Tools (once, about 2 minutes)

```bash
pip install pymavlink==2.4.50 dronecan==1.0.27 pyubx2==1.4.2   # pynmeagps comes with pyubx2
```

Lab 17.2 also needs `gcc` (with its sanitizers), the Arm compiler and Renode from Chapter 15, and
cppcheck from Chapter 16. The MAVLink capture needs the ArduPilot SITL build from Chapter 3.

## Run order

1. `python3 labs/ch17/proto/verify_libs.py --save` checks the book's protocol code
   (`proto/*.py`) against the real libraries. It needs all four libraries installed. The book's
   copy ran it in two environments and saved both halves to `results/verify_libs.txt`. All five
   lines must say PASS:
   - MAVLink 2: CRC_EXTRA and payload size of 47 messages, and 201 frames byte for byte;
   - DroneCAN `esc.RawCommand` for 4 and 8 ESCs: frames and 29-bit CAN IDs;
   - NMEA GGA (pynmeagps) and UBX NAV-PVT (pyubx2) parsed back.
2. `python3 labs/ch17/logic/capture.py` writes the two recordings (`results/sbus_capture.vcd`,
   `results/crsf_capture.vcd`) and the truth files (what was really sent).
3. `python3 labs/ch17/logic/la_decode.py` is Lab 17.1. It decodes both recordings, compares them
   with the truth, repeats the CRSF decode at 0.5 to 24 MS/s and at three wrong baud rates,
   and writes `results/lab17_1.txt` and three CSV tables.
4. `make -C labs/ch17/fw test | tee labs/ch17/results/crsf_test.txt` is Lab 17.2, part 1: the
   parser's host tests with AddressSanitizer and UBSan (about 20 s). `make -C labs/ch17/fw
   cppcheck` should print no findings.
5. `python3 labs/ch17/sim/run_rx.py` is Lab 17.2, part 2 (about 1 minute). It builds the bench
   firmware three times (`RC_MODE=0`, `1`, `2`) and runs each in Renode for 2.2 s, feeding 350
   CRSF frames into USART3 byte by byte at their real times. One frame has a flipped bit, one is
   cut short, and the link is lost from 1.0 to 1.5 s. Results: `results/rx_summary.txt`,
   `results/rx_latency.csv` and the boards' UART output.
6. `python3 labs/ch17/budget/buses.py` works out the bus budgets (UART frame times, I²C pull-ups,
   SPI and I²C read times, CAN frame lengths and DroneCAN bus load): `results/bus_budget.txt`.
7. `python3 labs/ch17/mavlink/capture_sitl.py` starts ArduCopter SITL on its own, records 15 s
   of its MAVLink bytes, and counts them (`results/sitl_mavlink.txt`). Use
   `capture_sitl.py --stats` to count the saved file again without SITL.

## The receiver driver (`fw/`)

| File | What it is |
|---|---|
| `crsf.h`, `crsf.c` | the parser: feed it one byte at a time; it checks sync, length, CRC and channel range, and keeps counters |
| `test_crsf.c`, `gen_vectors.py` | host tests; `gen_vectors.py` writes `test_vectors.h` (300 channel + 30 link frames, seed 17) |
| `main.c`, `startup.c` | the bench: USART3 receive interrupt at 420,000 baud, a 1 kHz control loop, failsafe after 300 ms, latency measurement |
| `renode/rd1_rx.repl` | Chapter 16's board, with the USART input clock set to 42 MHz (see below) |

The bench links `bsp.c`, `mini_libc.c` and the linker script from `../../ch16/fw`.

## What is real, what is simulated, what is assumed

- **Real:** the protocol rules and numbers, taken from the ArduPilot and PX4 source code and the
  TBS CRSF specification (each is named in the chapter). The MAVLink bytes in
  `results/sitl_mavlink.bin` were sent by the real ArduCopter 4.7.3 flight code (SITL). The
  checks against pymavlink, dronecan, pynmeagps and pyubx2 use those real libraries.
- **Simulated:** the logic-analyser recordings are made by `capture.py`, not by a probe on a
  real receiver. They are exact square edges with a set baud error (−0.9 % for CRSF), without
  the slow edges and ringing a real wire has. The STM32 runs in Renode, which runs instructions
  at a fixed speed (no caches or flash wait states), so the 13.3 µs latency of mode 2 will be a
  little different on real hardware.
- **Assumed:** the stick movements, the fault positions and the bus loads (message rates of a
  typical quadcopter) are the book's choices. The GNSS position in the NMEA and UBX examples is
  Kartavya Path in New Delhi; the geoid separation in the GGA example is only an example value.

**Renode's UART clock.** Renode times each received character from the USART's baud register
(BRR) and an input clock that it assumes to be 8 MHz unless told otherwise. Our firmware sets
BRR for a 42 MHz clock, so at first every frame arrived 3.25 ms late instead of 0.62 ms.
`rd1_rx.repl` sets `frequency: 42000000` for USART2 and USART3, which fixes it. On a real board
this cannot happen; the clock is what it is.

## Hardware version (Lab 17.1 on a real receiver)

You need a cheap 24 MHz, 8-channel USB logic analyser (the kind in Figure 17.x, a few hundred
rupees), a receiver bound to a transmitter, and a 5 V supply for the receiver.

1. On Windows, install PulseView (sigrok project, free) and the driver its installer offers for
   the analyser ("fx2lafw").
2. Connect the analyser's GND to the receiver's GND and CH0 to the receiver's signal pin (the
   TX pin of a CRSF receiver, the SBUS pin of an SBUS receiver). Do not connect the analyser's
   GND to anything else.
3. In PulseView choose 4 MHz (for CRSF, about 10 samples per bit) or 1 MHz (SBUS) and record
   about 100 ms.
4. Add the UART decoder: 420,000 baud, 8 data bits, no parity, 1 stop bit for CRSF; 100,000 baud,
   8 data bits, even parity, 2 stop bits and "invert RX" for SBUS. Look for the sync byte 0xC8
   (CRSF) or 0x0F (SBUS) at the start of each burst.
5. Save the recording as VCD (File → Export → Value Change Dump) and run
   `python3 labs/ch17/logic/la_decode.py my.vcd crsf` (or `sbus`) on it.
6. Move one stick slowly and check that one channel's value follows it.
