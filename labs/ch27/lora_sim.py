"""Lab 27.4: a software-defined LoRa modem, and why it works below the noise.

    tools/venv/bin/python labs/ch27/lora_sim.py

Complex baseband, one sample per chip (sample rate = bandwidth), ideal timing and frequency
(a real receiver must find these first). Each symbol is an up-chirp cyclically shifted by
the symbol value; the receiver multiplies by a down-chirp and takes an FFT. Symbol error rate
(SER) against SNR for SF6 to SF9, checked against the closed form for non-coherent M-ary
orthogonal signalling and compared with Semtech's demodulator SNR table (SX1276 Rev. 4,
Table 13). Writes results/lora.json.
"""
import json
from pathlib import Path

import numpy as np
from scipy import integrate, signal, special

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
SEMTECH = {6: -5.0, 7: -7.5, 8: -10.0, 9: -12.5, 10: -15.0, 11: -17.5, 12: -20.0}


def chirp(sf, sym):
    """Up-chirp of 2**sf chips, cyclically shifted by sym (0 .. 2**sf - 1)."""
    n_chips = 2 ** sf
    n = np.arange(n_chips)
    return np.exp(2j * np.pi * (n * n / (2 * n_chips) + (sym / n_chips - 0.5) * n))


def demod(rx, sf):
    """Rows of rx are symbols: de-chirp, FFT, pick the strongest bin."""
    down = np.conj(chirp(sf, 0))
    return np.argmax(np.abs(np.fft.fft(rx * down, axis=1)), axis=1)


def ser_sim(sf, snr_db, n_sym, rng, batch=2000):
    n_chips = 2 ** sf
    errors = 0
    done = 0
    sigma = np.sqrt(10 ** (-snr_db / 10) / 2)      # per real dimension; signal power 1
    table = np.array([chirp(sf, s) for s in range(n_chips)])
    while done < n_sym:
        k = min(batch, n_sym - done)
        syms = rng.integers(0, n_chips, k)
        noise = sigma * (rng.standard_normal((k, n_chips))
                         + 1j * rng.standard_normal((k, n_chips)))
        errors += int(np.sum(demod(table[syms] + noise, sf) != syms))
        done += k
    return errors / n_sym


def ser_theory(sf, snr_db):
    """Non-coherent detection of M = 2**sf orthogonal tones, Es/N0 = SNR * M."""
    m = 2 ** sf
    a = np.sqrt(2 * 10 ** (snr_db / 10) * m)          # peak / noise sigma in the FFT
    # P(correct) = int Rice(r; a) * (1 - exp(-r^2/2))^(M-1) dr
    def f(r):
        return (r * np.exp(-(r * r + a * a) / 2) * special.i0e(r * a) * np.exp(r * a)
                * (1 - np.exp(-r * r / 2)) ** (m - 1))
    pc, _ = integrate.quad(f, max(0.0, a - 12), a + 12, limit=200)
    return 1 - pc


def snr_at(ser_target, snrs, sers):
    """SNR where the measured SER curve crosses ser_target (log interpolation)."""
    s = np.log10(np.maximum(sers, 1e-9))
    t = np.log10(ser_target)
    for i in range(len(snrs) - 1):
        if s[i] >= t > s[i + 1]:
            return float(snrs[i] + (t - s[i]) * (snrs[i + 1] - snrs[i]) / (s[i + 1] - s[i]))
    return None


def main():
    RES.mkdir(exist_ok=True)
    rng = np.random.default_rng(27)
    out = {"curves": {}, "thresholds": {}}
    for sf in (6, 7, 8, 9):
        snrs = np.arange(SEMTECH[sf] - 6, SEMTECH[sf] + 2.01, 0.5)
        n = 40_000 if sf <= 7 else 20_000
        sim = [ser_sim(sf, s, n, rng) for s in snrs]
        th = [ser_theory(sf, s) for s in snrs]
        t2 = snr_at(1e-2, snrs, np.array(sim))
        t3 = snr_at(1e-3, snrs, np.array(sim))
        out["curves"][sf] = dict(snr=snrs.tolist(), sim=sim, theory=th, n=n)
        out["thresholds"][sf] = dict(ser1e2=t2, ser1e3=t3, semtech=SEMTECH[sf],
                                     gain_db=10 * np.log10(2 ** sf))
        print(f"SF{sf}: {2 ** sf:4d} chips/symbol, processing gain {10 * np.log10(2 ** sf):4.1f}"
              f" dB; SER 1e-2 at {t2:5.1f} dB, 1e-3 at {t3:5.1f} dB SNR;"
              f" Semtech table {SEMTECH[sf]:5.1f} dB")
        worst = max(abs(np.log10(max(a, 1e-6)) - np.log10(max(b, 1e-6)))
                    for a, b in zip(sim, th) if a > 3e-3)
        out["thresholds"][sf]["theory_fit_decades"] = worst
        print(f"      simulation vs closed form: within {worst:.2f} decades where SER > 3e-3")

    # one symbol at -10 dB, SF7: the time signal, its spectrogram and the de-chirped FFT
    sf, snr = 7, -10.0
    sym = 37
    x = np.concatenate([chirp(sf, s) for s in (0, 0, sym, 100)])
    sigma = np.sqrt(10 ** (-snr / 10) / 2)
    noisy = x + sigma * (rng.standard_normal(x.size) + 1j * rng.standard_normal(x.size))
    fft = np.abs(np.fft.fft(noisy[256:384] * np.conj(chirp(sf, 0)))) ** 2
    fr, tt, sxx = signal.spectrogram(x, fs=1.0, nperseg=32, noverlap=28,
                                     return_onesided=False)
    out["example"] = dict(sf=sf, snr=snr, sym=sym, fft_db=(10 * np.log10(fft)).tolist(),
                          peak_bin=int(np.argmax(fft)),
                          peak_over_mean=float(10 * np.log10(fft.max() / np.mean(
                              np.delete(fft, np.argmax(fft))))),
                          noisy_re=noisy.real[:512].tolist(), clean_re=x.real[:512].tolist(),
                          spec_f=np.fft.fftshift(fr).tolist(), spec_t=tt.tolist(),
                          spec=np.fft.fftshift(10 * np.log10(sxx + 1e-12), axes=0).tolist())
    print(f"\nSF7 at {snr:.0f} dB SNR, symbol {sym}: FFT peak in bin "
          f"{out['example']['peak_bin']}, {out['example']['peak_over_mean']:.1f} dB above the"
          f" mean of the other bins")

    # ExpressLRS 250 Hz: SF6 in 812.5 kHz
    t = out["thresholds"][6]["ser1e2"]
    floor = -174 + 10 * np.log10(812.5e3)
    out["elrs"] = dict(floor=floor, snr=t, ideal_sens=floor + t)
    print(f"ExpressLRS 250 Hz (SF6, 812.5 kHz): kTB {floor:.1f} dBm; with this ideal modem"
          f" and a noiseless front end SER 1e-2 at {floor + t:.1f} dBm; the table says -108")
    (RES / "lora.json").write_text(json.dumps(out))


if __name__ == "__main__":
    main()
