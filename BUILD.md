# Build & run

Three pieces: the Pico firmware, the Go server, the web app (static, served by the server).

## 1. Firmware (Raspberry Pi Pico 2 / RP2350)

Prereqs: a Rust toolchain (`rustup`) and either `picotool` (UF2 path, no probe needed) or
`probe-rs` (debug-probe path).

```
rustup target add thumbv8m.main-none-eabihf
cd firmware
cargo build --release
# ELF: target/thumbv8m.main-none-eabihf/release/betaflight-hil-emulator
```

**Flash via UF2 (no debug probe):**
```
picotool uf2 convert target/thumbv8m.main-none-eabihf/release/betaflight-hil-emulator bf-hil.uf2
# hold BOOTSEL, plug in the Pico, then copy bf-hil.uf2 to the RP2350 drive
```

**Flash via a debug probe (dev loop):**
```
cargo run --release        # .cargo/config.toml runs `probe-rs run --chip RP235x`
```

The Pico enumerates as a USB-CDC serial device named **"Quad HIL"** and streams telemetry.

## 2. Server (Go)

Prereqs: Go 1.21+.

```
cd server
go build -o betaflight-hil-server .
```

Find the two serial devices:
- **macOS:** `ls /dev/cu.usbmodem*` — one is the Pico ("Quad HIL"), one is the Betaflight VCP.
- **Linux:** `ls /dev/ttyACM*`.

Run it:
```
./betaflight-hil-server --pico /dev/cu.usbmodemXXXX --bf /dev/cu.usbmodemYYYY --port 8080 --www ../web
```
- `--pico` Pico CDC device (telemetry + control).
- `--bf` Betaflight VCP (MSP — RC pump + state). Omit to run in observe-only mode.
- `--www` path to the `web/` directory (default `../web`).

## 3. Fly it

Open **http://localhost:8080**. The page shows a 3D quad, live gyro/accel/RC/motor
readouts, and turbulence + ground-effect controls. Arm, add throttle, and pilot with the
on-screen / keyboard controls. In ANGLE mode the sticks command a tilt angle and the craft
returns to level on release; in ACRO they command rates.

## Recommended bring-up order

1. Flash the Pico, wire per [HARDWARE.md](HARDWARE.md), apply the
   [Betaflight config](BETAFLIGHT-SETUP.md), calibrate the accelerometer.
2. **Power the Pico first, then the FC** (FC reset mid-I2C can wedge the Pico slave).
3. Start the server, open the browser, confirm telemetry is live, then arm and fly.
