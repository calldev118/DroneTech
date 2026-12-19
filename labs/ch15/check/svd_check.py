"""Check every register address in labs/ch15/fw/regs.h against ST's SVD file.

    python3 labs/ch15/check/svd_check.py

An SVD ("System View Description") file is the chip maker's machine-readable
register map: every peripheral's base address, and every register's offset and
reset value. IDEs use it to show registers by name while debugging. This script
  1. finds the SVD (Renode's download cache in tools/renode/home, or downloads
     it into tools/cache/svd);
  2. compiles a tiny host program that prints the address of each register
     named below, computed by the C compiler from regs.h;
  3. compares the two and prints a table (results/svd_check.csv).
A wrong offset in a hand-written header is a classic silent bug: the code
compiles, runs, and writes the wrong register.
"""
import gzip
import subprocess
import sys
import urllib.request
import xml.etree.ElementTree as ET
from pathlib import Path

sys.dont_write_bytecode = True
LAB = Path(__file__).resolve().parents[1]
ROOT = LAB.parents[1]
FW = LAB / "fw"
RES = LAB / "results"
URL = "https://dl.antmicro.com/projects/renode/svd/STM32F40x.svd.gz"

# (C expression in regs.h terms, SVD peripheral, SVD register)
CHECKS = [
    ("&FLASH->ACR", "FLASH", "ACR"),
    ("&RCC->CR", "RCC", "CR"), ("&RCC->PLLCFGR", "RCC", "PLLCFGR"), ("&RCC->CFGR", "RCC", "CFGR"),
    ("&RCC->AHB1ENR", "RCC", "AHB1ENR"), ("&RCC->APB1ENR", "RCC", "APB1ENR"),
    ("&RCC->APB2ENR", "RCC", "APB2ENR"),
    ("&GPIOA->MODER", "GPIOA", "MODER"), ("&GPIOA->OSPEEDR", "GPIOA", "OSPEEDR"),
    ("&GPIOA->BSRR", "GPIOA", "BSRR"), ("&GPIOA->AFR[0]", "GPIOA", "AFRL"),
    ("&GPIOA->AFR[1]", "GPIOA", "AFRH"), ("&GPIOD->ODR", "GPIOD", "ODR"),
    ("&GPIOC->ODR", "GPIOC", "ODR"), ("&PWR_CR", "PWR", "CR"),
    ("&USART2->SR", "USART2", "SR"), ("&USART2->DR", "USART2", "DR"),
    ("&USART2->BRR", "USART2", "BRR"), ("&USART2->CR1", "USART2", "CR1"),
    ("&SPI1->CR1", "SPI1", "CR1"), ("&SPI1->CR2", "SPI1", "CR2"),
    ("&SPI1->SR", "SPI1", "SR"), ("&SPI1->DR", "SPI1", "DR"),
    ("&TIM2->CR1", "TIM2", "CR1"), ("&TIM2->DIER", "TIM2", "DIER"), ("&TIM2->SR", "TIM2", "SR"),
    ("&TIM2->EGR", "TIM2", "EGR"), ("&TIM2->PSC", "TIM2", "PSC"), ("&TIM2->ARR", "TIM2", "ARR"),
    ("&TIM5->CNT", "TIM5", "CNT"),
    ("&TIM1->ARR", "TIM1", "ARR"), ("&TIM1->CCR[0]", "TIM1", "CCR1"), ("&TIM1->CCR[3]", "TIM1", "CCR4"),
    ("&TIM1->DCR", "TIM1", "DCR"), ("&TIM1->DMAR", "TIM1", "DMAR"),
    ("&TIM1->CCMR1", "TIM1", "CCMR1_Output"), ("&TIM1->CCER", "TIM1", "CCER"),
    ("&TIM1->BDTR", "TIM1", "BDTR"),
    ("&DMA2->LISR", "DMA2", "LISR"), ("&DMA2->LIFCR", "DMA2", "LIFCR"),
    ("&DMA2->S[0].CR", "DMA2", "S0CR"), ("&DMA2->S[0].NDTR", "DMA2", "S0NDTR"),
    ("&DMA2->S[0].PAR", "DMA2", "S0PAR"), ("&DMA2->S[0].M0AR", "DMA2", "S0M0AR"),
    ("&DMA2->S[3].CR", "DMA2", "S3CR"), ("&DMA2->S[3].NDTR", "DMA2", "S3NDTR"),
    ("&DMA2->HIFCR", "DMA2", "HIFCR"), ("&DMA2->S[5].CR", "DMA2", "S5CR"),
    ("&DMA2->S[5].PAR", "DMA2", "S5PAR"),
    ("&DMA2->S[7].FCR", "DMA2", "S7FCR"),
]


def svd_path():
    for p in (ROOT / "tools" / "renode" / "home").rglob("bin*"):
        try:
            head = gzip.open(p).read(200) if p.read_bytes()[:2] == b"\x1f\x8b" else p.read_bytes()[:200]
        except OSError:
            continue
        if b"STM32F40x" in p.read_bytes()[:400] or b"<device" in head:
            return p
    cache = ROOT / "tools" / "cache" / "svd" / "STM32F40x.svd.gz"
    if not cache.exists():
        cache.parent.mkdir(parents=True, exist_ok=True)
        req = urllib.request.Request(URL, headers={"User-Agent": "Mozilla/5.0"})
        cache.write_bytes(urllib.request.urlopen(req, timeout=60).read())
    return cache


def load_svd(path):
    raw = path.read_bytes()
    if raw[:2] == b"\x1f\x8b":
        raw = gzip.decompress(raw)
    dev = ET.fromstring(raw)
    periph = {p.findtext("name"): p for p in dev.iter("peripheral")}
    regs = {}
    for name, p in periph.items():
        src = periph[p.get("derivedFrom")] if p.get("derivedFrom") else p
        base = int(p.findtext("baseAddress"), 0)
        for r in src.iter("register"):
            regs[(name, r.findtext("name"))] = base + int(r.findtext("addressOffset"), 0)
    return regs


def c_addresses():
    tmp = ROOT / "tools" / "cache" / "svd"
    tmp.mkdir(parents=True, exist_ok=True)
    src = ['#include <stdio.h>', '#include <stdint.h>', f'#include "{FW / "regs.h"}"', "int main(void){"]
    src += [f'  printf("%lx\\n", (unsigned long)(uintptr_t)({e}));' for e, _, _ in CHECKS]
    src += ["  return 0; }"]
    (tmp / "regcheck.c").write_text("\n".join(src))
    subprocess.run(["gcc", "-O0", "-o", str(tmp / "regcheck"), str(tmp / "regcheck.c")], check=True)
    out = subprocess.run([str(tmp / "regcheck")], capture_output=True, text=True, check=True).stdout
    return [int(x, 16) for x in out.split()]


def main():
    svd = load_svd(svd_path())
    mine = c_addresses()
    RES.mkdir(exist_ok=True)
    bad = 0
    with open(RES / "svd_check.csv", "w") as f:
        f.write("register,regs_h,svd,match\n")
        for (expr, per, reg), a in zip(CHECKS, mine):
            s = svd.get((per, reg))
            if s is None:   # ST's file calls GPIOA's OSPEEDR "GPIOB_OSPEEDR": SVDs have typos too
                s = next((v for (pp, r), v in svd.items() if pp == per and r.endswith('_' + reg)), None)
            ok = s == a
            bad += not ok
            f.write(f"{per}_{reg},0x{a:08X},{'' if s is None else f'0x{s:08X}'},{ok}\n")
            print(f"  {'ok ' if ok else 'BAD'} {per + '_' + reg:14s} regs.h 0x{a:08X}   SVD "
                  f"{'missing' if s is None else f'0x{s:08X}'}")
    print(f"{len(CHECKS) - bad} of {len(CHECKS)} registers match ST's SVD")
    sys.exit(1 if bad else 0)


if __name__ == "__main__":
    main()
