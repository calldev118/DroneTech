"""What DMA saves: the CPU cost of moving bytes three ways (Chapter 15, Section 15.3).

    python3 labs/ch15/dma/bandwidth.py

Polling: the CPU waits for every byte. Interrupt per byte: the CPU is free
between bytes but pays entry, handler and exit for each. DMA: the CPU sets up
a transfer and takes one interrupt at the end. Cycle counts are typical
Cortex-M4 figures (12 entry + about 20 handler + 10 exit = 42 per interrupt);
the DMA set-up is what Renode measured for the bench firmware (0.5 us).
Writes results/dma_cost.csv.
"""
import sys
from pathlib import Path

sys.dont_write_bytecode = True
RES = Path(__file__).resolve().parents[1] / "results"
F = 168e6
ISR = 42                      # cycles per byte interrupt
DMA_SETUP_US, DMA_END = 0.5, 50


def costs(n_bytes, bit_rate, bits_per_byte=8):
    t_bus = n_bytes * bits_per_byte / bit_rate * 1e6          # us on the wire
    poll = t_bus + n_bytes * 10 / F * 1e6                     # waiting + 10 cycles a byte
    irq = n_bytes * ISR / F * 1e6
    dma = DMA_SETUP_US + DMA_END / F * 1e6
    return t_bus, poll, irq, dma


def main():
    RES.mkdir(exist_ok=True)
    jobs = [("IMU read, 15 B, SPI 10.5 MHz", 15, 10.5e6, 8, (1000, 4000, 8000)),
            ("IMU read, 15 B, SPI 24 MHz", 15, 24e6, 8, (8000,)),
            ("CRSF frame, 26 B, 420 kbaud", 26, 420e3, 10, (500,)),
            ("DShot600, 4 motors bit-banged", 16, 600e3, 1, (1000, 8000))]
    with open(RES / "dma_cost.csv", "w") as f:
        f.write("job,rate_hz,bus_us,poll_us,irq_us,dma_us,poll_load,irq_load,dma_load\n")
        for name, n, rate, bpb, rates in jobs:
            t_bus, poll, irq, dma = costs(n, rate, bpb)
            if name.startswith("DShot"):
                poll, irq = t_bus, t_bus                         # bit-banging holds the CPU
            for hz in rates:
                loads = [x * hz / 1e6 for x in (poll, irq, dma)]
                print(f"  {name:31s} at {hz:5d} Hz: wire {t_bus:6.2f} us | CPU: poll {poll:6.2f} us "
                      f"({loads[0]:6.1%}), IRQ {irq:5.2f} us ({loads[1]:5.1%}), DMA {dma:4.2f} us "
                      f"({loads[2]:5.2%})")
                f.write(f"\"{name}\",{hz},{t_bus:.3f},{poll:.3f},{irq:.3f},{dma:.3f},"
                        + ",".join(f"{x:.5f}" for x in loads) + "\n")
    print("wrote results/dma_cost.csv")


if __name__ == "__main__":
    main()
