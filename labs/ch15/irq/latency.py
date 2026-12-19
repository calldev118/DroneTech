"""Interrupts, priorities and the loop's time budget (Chapter 15, Section 15.4).

    python3 labs/ch15/irq/latency.py      (run sim/run_bench.py first)

Cortex-M4 facts (ARM Cortex-M4 Technical Reference Manual): entering an
interrupt takes 12 cycles (the core pushes 8 registers itself), going straight
from one handler to the next ("tail-chaining") 6. With the FPU in use and a
handler that also uses it, 18 more words are stacked (lazily, only if needed).
This program prints RD-1's priority plan, turns the Renode timeline into a
real-chip estimate (Renode moves SPI bytes instantly; the real bus takes
11.4 us for 15 bytes at 10.5 MHz) and writes results/irq_timeline.csv.
"""
import csv
import sys
from pathlib import Path

sys.dont_write_bytecode = True
RES = Path(__file__).resolve().parents[1] / "results"
F_CPU = 168e6
SPI_HZ, BYTES = 84e6 / 8, 15

PRIORITIES = [  # NVIC value (lower = more urgent), source, why
    (0x10, "DMA2 stream 0 (IMU read done)", "frees the SPI bus and the chip select at once"),
    (0x10, "DMA2 stream 5 (DShot burst done)", "the next frame must not start late"),
    (0x20, "TIM2 update (1 kHz loop tick)", "starts each sample on time"),
    (0x40, "USART1 (CRSF receiver)", "a byte every 24 us at 420 kbaud: must not be lost"),
    (0x80, "USB (configuration link)", "the person can wait a millisecond"),
    (0xF0, "SysTick (1 ms clock), USART2 (debug text)", "least urgent: never delay the loop"),
]


def main():
    RES.mkdir(exist_ok=True)
    print("Interrupt costs at 168 MHz")
    for what, cyc in [("entry (8 registers stacked)", 12), ("tail-chain to the next handler", 6),
                      ("entry with FPU context (26 words)", 29), ("return", 10)]:
        print(f"  {what:36s} {cyc:3d} cycles = {cyc / F_CPU * 1e9:5.0f} ns")
    print("\nRD-1 priority plan (STM32: 16 levels, the top 4 bits of each byte)")
    for p, src, why in PRIORITIES:
        print(f"  0x{p:02X}  {src:40s} {why}")

    rows = list(csv.DictReader(open(RES / "bench_timeline.csv")))
    r = rows[1]
    t0 = float(r["tick_us"])
    dma = float(r["dma_done_us"]) - t0
    w0, w1 = float(r["work_start_us"]) - t0, float(r["work_end_us"]) - t0
    spi = BYTES * 8 / SPI_HZ * 1e6
    print(f"\nRenode (instructions at 168 per us, SPI instant): DMA done {dma:.2f} us, "
          f"work {w0:.2f} to {w1:.2f} us after the tick")
    start = 0.5                                              # ISR entry and DMA set-up (Renode)
    real = dict(tick=0.0, spi_start=start, spi_end=start + spi, work0=start + spi + (w0 - dma),
                work1=start + spi + (w1 - dma))
    print(f"real chip (estimate): SPI {spi:.2f} us, motors ready {real['work1']:.1f} us after the tick")
    for hz in (1000, 4000, 8000):
        cpu = (start + (w1 - w0) + 0.3) * hz / 1e6          # + DMA-done handler
        print(f"  {hz:5d} Hz loop: CPU busy {cpu * 100:4.1f} % for reading, scaling, DShot; "
              f"{(1e6 / hz - real['work1']):6.1f} us left in each period")
    with open(RES / "irq_timeline.csv", "w") as f:
        f.write("case,event,start_us,end_us\n")
        f.write(f"renode,TIM2 handler + DMA set-up,0,{start}\n")
        f.write(f"renode,SPI transfer (instant),{start},{dma}\n")
        f.write(f"renode,DMA-done handler,{dma},{w0}\n")
        f.write(f"renode,scale + filter + DShot,{w0},{w1}\n")
        f.write(f"real,TIM2 handler + DMA set-up,0,{start}\n")
        f.write(f"real,SPI transfer (CPU free),{start},{real['spi_end']}\n")
        f.write(f"real,DMA-done handler,{real['spi_end']},{real['work0']}\n")
        f.write(f"real,scale + filter + DShot,{real['work0']},{real['work1']}\n")
    print("wrote results/irq_timeline.csv")


if __name__ == "__main__":
    main()
