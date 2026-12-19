"""Where the bench firmware sits in the STM32F405's memory (Chapter 15, Section 15.2).

    python3 labs/ch15/mem/memory_map.py      (build fw first: make -C labs/ch15/fw)

Reads the ELF with arm-none-eabi-size and -nm: the size of each section and the
largest functions and variables, and prints the chip's memory map with them.
Writes results/memory.csv and results/symbols.csv.
"""
import subprocess
import sys
from pathlib import Path

sys.dont_write_bytecode = True
LAB = Path(__file__).resolve().parents[1]
ROOT = LAB.parents[1]
ELF = LAB / "fw" / "build" / "rd1_bench.elf"
BIN = next((ROOT / "tools" / "arm").glob("*/bin"))
RES = LAB / "results"

MAP = [  # start, size, region, what it is
    (0x00000000, 0x00100000, "Boot alias", "flash, system memory or SRAM, chosen by BOOT0/BOOT1"),
    (0x08000000, 0x00100000, "Flash 1 MB", "program; sectors 4 x 16 KB, 64 KB, 7 x 128 KB"),
    (0x10000000, 0x00010000, "CCM RAM 64 KB", "CPU data bus only: no DMA"),
    (0x1FFF0000, 0x00007800, "System memory 30 KB", "ST's bootloader (USART, USB DFU, CAN)"),
    (0x20000000, 0x00020000, "SRAM 128 KB", "112 KB + 16 KB; data, stack, DMA buffers"),
    (0x40000000, 0x20000000, "Peripherals", "APB1, APB2, AHB1, AHB2 registers"),
    (0xE0000000, 0x00100000, "Cortex-M4 core", "NVIC, SysTick, SCB, DWT, ITM, MPU"),
]


def main():
    RES.mkdir(exist_ok=True)
    out = subprocess.run([str(BIN / "arm-none-eabi-size"), "-A", "-d", str(ELF)],
                         capture_output=True, text=True, check=True).stdout
    sec = {}
    for line in out.splitlines():
        p = line.split()
        if len(p) == 3 and p[0].startswith("."):
            sec[p[0]] = (int(p[1]), int(p[2]))
    flash = sum(sec[s][0] for s in (".isr_vector", ".text", ".ARM.exidx", ".data") if s in sec)
    ram = sum(sec[s][0] for s in (".data", ".bss") if s in sec)
    print("Sections of rd1_bench.elf")
    for s, (size, addr) in sec.items():
        if not s.startswith((".debug", ".comment", ".ARM.attributes")):
            print(f"  {s:12s} {size:6d} bytes at 0x{addr:08X}")
    print(f"  flash used {flash} B of 1,048,576 ({flash / 1048576:.2%}); "
          f"RAM {ram} B + stack of 131,072")
    nm = subprocess.run([str(BIN / "arm-none-eabi-nm"), "-S", "--size-sort", "-r", "-C", str(ELF)],
                        capture_output=True, text=True, check=True).stdout
    syms = []
    for line in nm.splitlines():
        p = line.split()
        if len(p) == 4 and int(p[1], 16) < 0x100000:     # skip linker constants such as _estack
            syms.append((p[3], int(p[1], 16), p[2], int(p[0], 16)))
    print("Largest functions (T/t) and variables (B/b/D/d)")
    for name, size, kind, addr in syms[:12]:
        print(f"  {name:26s} {size:5d} B  {'code' if kind in 'Tt' else 'data'}  0x{addr:08X}")
    print("\nSTM32F405 memory map (RM0090 section 2.3)")
    for start, size, region, what in MAP:
        print(f"  0x{start:08X}-0x{start + size - 1:08X}  {region:20s} {what}")
    with open(RES / "memory.csv", "w") as f:
        f.write("section,bytes,address\n")
        for s, (size, addr) in sec.items():
            if not s.startswith((".debug", ".comment", ".ARM.attributes")):
                f.write(f"{s},{size},0x{addr:08X}\n")
    with open(RES / "symbols.csv", "w") as f:
        f.write("symbol,bytes,kind,address\n")
        for name, size, kind, addr in syms:
            f.write(f"{name},{size},{kind},0x{addr:08X}\n")
    print("wrote results/memory.csv and results/symbols.csv")


if __name__ == "__main__":
    main()
