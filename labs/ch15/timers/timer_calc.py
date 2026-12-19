"""Timer and clock arithmetic for an STM32 flight controller (Chapter 15, Section 15.3).

    python3 labs/ch15/timers/timer_calc.py

A timer counts its clock divided by (PSC + 1) and wraps after ARR + 1 counts:
    f_update = f_timer / ((PSC + 1) (ARR + 1))
For PWM, the compare register CCR sets the high time: duty = CCR / (ARR + 1).
The same arithmetic gives the UART baud-rate divider and the DShot bit timing.
Writes results/timers.csv and results/waveforms.csv (for the book's figure).
"""
import sys
from pathlib import Path

import numpy as np

sys.dont_write_bytecode = True
RES = Path(__file__).resolve().parents[1] / "results"


def psc_arr(f_timer, f_target, resolution_hz=None, bits=16):
    """Smallest prescaler that fits ARR in the counter (or gives the resolution asked)."""
    if resolution_hz:
        psc = round(f_timer / resolution_hz) - 1
        arr = round(resolution_hz / f_target) - 1
    else:
        psc = 0
        while f_timer / (psc + 1) / f_target - 1 > 2 ** bits - 1:
            psc += 1
        arr = round(f_timer / (psc + 1) / f_target) - 1
    f = f_timer / ((psc + 1) * (arr + 1))
    return psc, arr, f


def dshot(f_timer, rate_k):
    """ARR, T1H and T0H counts for DShotNNN on a timer clock (75 % / 37.5 %)."""
    counts = f_timer / (rate_k * 1e3)
    arr = round(counts) - 1
    t1h, t0h = round(0.75 * (arr + 1)), round(0.375 * (arr + 1))
    bit_err = (arr + 1) / counts - 1
    return arr, t1h, t0h, bit_err


def usart_brr(f_pclk, baud, over8=False):
    """STM32F4 USART divider: mantissa and fraction (16x oversampling)."""
    ov = 8 if over8 else 16
    div = f_pclk / (ov * baud)
    mant, frac = int(div), round((div - int(div)) * ov)
    if frac == ov:
        mant, frac = mant + 1, 0
    actual = f_pclk / (ov * (mant + frac / ov))
    return mant, frac, actual, actual / baud - 1


def main():
    RES.mkdir(exist_ok=True)
    rows = []
    print("Loop and PWM timers (STM32F405: APB1 timers 84 MHz, APB2 timers 168 MHz)")
    for name, ft, f, res, bits in [("1 kHz loop, TIM2 (32-bit)", 84e6, 1000, None, 32),
                                   ("1 kHz loop, TIM3 (16-bit)", 84e6, 1000, None, 16),
                                   ("8 kHz loop, TIM2", 84e6, 8000, None, 32),
                                   ("400 Hz ESC PWM, 1 us steps", 84e6, 400, 1e6, 16),
                                   ("50 Hz servo PWM, 1 us steps", 84e6, 50, 1e6, 16),
                                   ("24 kHz ESC switching, TIM1", 168e6, 24000, None, 16)]:
        psc, arr, fa = psc_arr(ft, f, res, bits)
        print(f"  {name:28s} PSC {psc:4d}  ARR {arr:6d}  -> {fa:10.3f} Hz")
        rows.append((name, ft, psc, arr, fa))
    pw = 1500
    print(f"  1,500 us pulse at 400 Hz: CCR = {pw} (1 us per count), duty {pw / 2500:.0%}")

    print("\nDShot bit timing (T1H 75 %, T0H 37.5 %)")
    for chip, ft in [("F405 TIM1/8", 168e6), ("F722 TIM1/8", 216e6), ("H743 TIM1/8", 240e6)]:
        for rate in (150, 300, 600, 1200):
            arr, t1, t0, e = dshot(ft, rate)
            print(f"  {chip:12s} DShot{rate:<5d} ARR {arr:4d}  T1H {t1:4d}  T0H {t0:4d}  "
                  f"bit {(arr + 1) / ft * 1e6:6.3f} us  error {e * 100:+.2f} %")
            rows.append((f"DShot{rate} {chip}", ft, 0, arr, ft / (arr + 1)))

    print("\nInput capture: an RC PWM pulse (1,000 to 2,000 us) timed at 1 MHz")
    print("  resolution 1 us = 0.1 % of the 1,000 us range; at 84 MHz: 0.0012 %")

    print("\nUSART dividers")
    for pclk, baud, what in [(42e6, 115200, "debug console"), (42e6, 420000, "CRSF receiver"),
                             (84e6, 420000, "CRSF on USART1/6"), (42e6, 921600, "fast telemetry"),
                             (16e6, 115200, "16 MHz HSI only")]:
        m, fr, act, err = usart_brr(pclk, baud)
        print(f"  {pclk / 1e6:4.0f} MHz {baud:7d} baud ({what:16s}) BRR {m}.{fr:02d}/16 -> "
              f"{act:9.0f} baud, {err * 100:+.2f} %")
        rows.append((f"USART {baud} at {pclk / 1e6:.0f} MHz", pclk, m, fr, act))

    with open(RES / "timers.csv", "w") as f:
        f.write("item,f_clock_hz,psc_or_mant,arr_or_frac,result\n")
        for r in rows:
            f.write(f"\"{r[0]}\",{r[1]:.0f},{r[2]},{r[3]},{r[4]:.4f}\n")

    # Waveforms for the figure: counter, compare, PWM output; capture edges; DShot frame
    t = np.linspace(0, 3 * 2500, 3001)                    # us, three 400 Hz periods
    cnt = np.mod(t, 2500)
    pwm = (cnt < 1500).astype(float)
    np.savetxt(RES / "waveforms.csv", np.column_stack([t, cnt, pwm]), delimiter=",",
               header="t_us,counter,pwm", comments="", fmt="%.3f")
    print("\nwrote results/timers.csv and results/waveforms.csv")


if __name__ == "__main__":
    main()
