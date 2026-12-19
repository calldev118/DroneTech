# Chapter 1 labs

| File | What it does | Book reference |
|---|---|---|
| `hover_vs_cruise.py` | Hover power and flight time of a 2 kg quadcopter (RD-2) against cruise power of a 2 kg fixed-wing on the same battery | Worked examples 1.1 and 1.2, Lab 1.1 |

## Run

In WSL2 Ubuntu (set up in Chapter 3), or any computer with Python 3:

```
python3 labs/ch01/hover_vs_cruise.py
```

It needs only the Python standard library. Change the inputs at the top of the
file (mass, propeller size, air density, L/D) and run it again; Lab 1.1 lists
the changes to try.

Expected output with the default inputs: quadcopter 237.2 W and 15.0 min;
fixed-wing 56.6 W and 62.8 min; power ratio 4.19.
