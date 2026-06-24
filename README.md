# Betaflight HIL

**Fly your real Betaflight flight controller in your browser — no drone, no props, no risk.**

A ~$15 Raspberry Pi Pico 2 (RP2350) pretends to be the flight controller's IMU and
motors: it emulates an **MPU6050 gyro + accelerometer** over I2C, decodes the FC's
**motor outputs**, runs a **QUADX quadcopter physics model**, and feeds the resulting
motion back to the FC as sensor data. Your flight controller runs its **real, unmodified
firmware** and believes it is flying. A small web app lets you pilot it, with turbulence
and ground effect.

This is **hardware-in-the-loop (HIL)**, not SITL: you exercise the actual compiled
firmware on the actual silicon — its real timing, I2C, DMA, and scheduler — not a PC build.

> **v0.1 — early release.** It works end-to-end on the reference setup (STM32F411 +
> Betaflight 4.x) and flies stably in ANGLE and ACRO. It is *not yet* parameterized for
> every board / motor protocol / frame — expect to add config (pin maps, scales, frame
> mix, protocol) to fit your hardware. PRs welcome. See [Status & roadmap](#status--roadmap).

## What it's good for

- **Tune & test without crashing** — PID tuning, rates, mode setup, failsafe behavior, all
  on the firmware you actually fly, with zero risk to a real aircraft.
- **Betaflight / firmware development** — regression-test the real binary on real silicon.
- **Closed-loop AI development** — the control loop closes through the emulator on real
  silicon, so an AI coding agent can develop and regression-test closed-loop control firmware
  against it: flash the controller, command it, observe how the simulated plant reacts, fix,
  and repeat.

## How it works

```
 Betaflight FC (real firmware)            Raspberry Pi Pico 2 (RP2350)
   STM32, e.g. F411 "Black Pill"            the emulator
   ┌───────────────────────┐               ┌─────────────────────────────┐
   │ gyro/accel read (I2C) ◄├───── I2C ─────┤► MPU6050 register model      │
   │ motor outputs (PWM)   ─┤───── GPIO ────►│  PWM/ONESHOT125 decode       │
   │ MSP over USB          ─┤               │  QUADX physics (rates,        │
   └───────────┬───────────┘               │  attitude, accel, turbulence) │
               │ USB (MSP)                 └──────────────┬──────────────┘
               │                                          │ USB (telemetry)
          ┌────▼──────────────── server (Go) ─────────────▼────┐
          │  pumps RC into the FC, reads its state, serves /ws  │
          └───────────────────────┬─────────────────────────────┘
                                   │ WebSocket
                            ┌──────▼───────┐
                            │  browser app  │  3D view + sticks + telemetry
                            └───────────────┘
```

- **firmware/** — the RP2350 emulator (Rust, `no_std`).
- **server/** — a Go bridge: FC MSP ↔ Pico telemetry ↔ browser WebSocket.
- **web/** — the browser flight view (Babylon.js 3D, keyboard/stick control, accel/gyro/RC
  readouts, turbulence + ground-effect controls).

## Quickstart

1. **Wire it up** — Pico ↔ FC I2C + motor lines + ground, with I2C pull-ups. See
   [HARDWARE.md](HARDWARE.md).
2. **Flash the Pico** — build the firmware and drag the UF2 to the Pico (or use a debug
   probe). See [BUILD.md](BUILD.md).
3. **Configure Betaflight** — paste the CLI config (gyro on I2C, MSP RX, ANGLE box, etc.).
   See [BETAFLIGHT-SETUP.md](BETAFLIGHT-SETUP.md).
4. **Run the server & open the browser** — `cd server && go run . --pico <pico> --bf <fc>`
   then open `http://localhost:8080`. See [BUILD.md](BUILD.md).

## Status & roadmap

v0.1 is a working slice, hard-tuned for one reference rig. To make it usable across setups,
the parameters that are currently constants should become config:

- **Pin map** (FC ↔ Pico I2C + motor wires) — currently fixed in firmware + Betaflight resources.
- **Frame mix** — QUADX only; other mixes (hex, tri, custom) not yet modeled.
- **Motor protocol** — PWM / ONESHOT125 auto-detected; DShot is not (it needs DMA the FC
  may not have free — see the notes; that's why this rig uses analog PWM).
- **Sensor scale / orientation** — accel ±16g (2048 LSB/g) and gyro ±2000 dps (16.4 LSB/dps)
  match Betaflight defaults; board alignment is identity.
- **Physics constants** — mass, thrust coefficient, drag, turbulence, ground effect are
  tuned values, not per-airframe.

Contributions that turn these into runtime/CLI config (so it flies any board + frame) are
the most useful next step.

## License

MIT — see [LICENSE](LICENSE).
