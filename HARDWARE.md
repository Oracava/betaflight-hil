# Hardware & wiring

## Bill of materials (~$15 + your FC)

| Item | Notes |
|---|---|
| Raspberry Pi Pico 2 (RP2350) | the emulator. Pico 2 / Pico 2 W both fine. |
| A Betaflight flight controller | **reference: STM32F411 "Black Pill" running Betaflight 4.x** with an I2C **MPU6050** gyro driver available. Other STM32 FCs should work with pin-map changes. |
| 2× resistors, ~2.2 kΩ | I2C pull-ups (SDA, SCL) to 3.3 V. (For 100 kHz you can get away with weaker / the internal ones; 400 kHz needs ~2.2 kΩ.) |
| Jumper wires | 7 signal + common ground. |
| 2× USB cables | Pico → host, FC → host. |

## Wiring (reference: STM32F411)

All signals are **3.3 V**. **Common ground is mandatory.** The Pico is **not 5 V
tolerant** — pull-ups go to **3.3 V**, never 5 V.

### I2C — gyro/accel (the FC is the master, the Pico is the slave)

| Signal | FC pin | Pico pin | Pull-up |
|---|---|---|---|
| SDA | PB7 | GP0 | 2.2 kΩ → 3.3 V |
| SCL | PB6 | GP1 | 2.2 kΩ → 3.3 V |

### Motor outputs (FC drives, Pico decodes)

| Motor | FC pin | Pico pin |
|---|---|---|
| M1 | PA6 | GP3 |
| M2 | PA7 | GP4 |
| M3 | PA8 | GP2 |
| M4 | PA9 | GP13 |

### Power / ground

- **GND ↔ GND** between the FC and the Pico (required).
- Each board is powered over its own USB.

```
        FC (STM32F411)                    Pico 2 (RP2350)
        PB7 SDA ───────────[2.2k→3V3]──────── GP0
        PB6 SCL ───────────[2.2k→3V3]──────── GP1
        PA6 M1  ───────────────────────────── GP3
        PA7 M2  ───────────────────────────── GP4
        PA8 M3  ───────────────────────────── GP2
        PA9 M4  ───────────────────────────── GP13
        GND     ───────────────────────────── GND
```

## Notes

- **Why analog PWM and not DShot:** on this generic F411, four DShot outputs + the I2C
  gyro overcommit DMA, and DShot bitbang fails to init — so the FC drives motors as analog
  PWM, which needs no DMA. The emulator auto-detects PWM (1000–2000 µs) and ONESHOT125
  (125–250 µs). DShot decoding is not implemented.
- **Pull-ups matter:** with weak/no external pull-ups the I2C gyro may not be detected
  reliably above ~100 kHz. 2.2 kΩ to 3.3 V lets the bus run at 400 kHz for a faster loop.
- **The firmware includes an I2C line self-test** (writes results to a debug register) that
  reports whether each line is pulled up / shorted — handy when bringing up the wiring.
