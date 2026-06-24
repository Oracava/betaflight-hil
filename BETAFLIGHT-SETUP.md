# Betaflight configuration

Reference config for an **STM32F411 + Betaflight 4.x**. Paste it into the Betaflight
Configurator **CLI** tab (adjust `resource` pins for a different board). This tells the FC
to use the emulated MPU6050 on I2C, take RC over MSP (so the server can pilot it), and run
analog-PWM motors.

```
# --- pins (STM32F411 reference; change for your board) ---
resource MOTOR 1 A06
resource MOTOR 2 A07
resource MOTOR 3 A08
resource MOTOR 4 A09
resource I2C_SCL 1 B06
resource I2C_SDA 1 B07
timer A06 AF2
timer A07 AF2
timer A08 AF1
timer A09 AF1

# --- gyro/accel on the emulated MPU6050 over I2C1 ---
set gyro_1_bustype = I2C
set gyro_1_i2cBus = 1
set i2c1_clockspeed_khz = 100      # 400 for a faster loop IF you have 2.2k pull-ups

# --- RC over MSP so the server can pilot (no radio needed) ---
feature -RX_SERIAL
feature RX_MSP
feature TELEMETRY
feature OSD
set msp_override_channels_mask = 262143
set msp_override_failsafe = ON
aux 0 0 0 1700 2100                 # ARM on AUX1
aux 1 1 1 1700 2100                 # ANGLE on AUX2 (self-leveling; remove to fly ACRO)

# --- motors as analog PWM (no DMA conflict with the I2C gyro) ---
set motor_pwm_protocol = PWM

# --- make it arm + fly in the loop ---
set small_angle = 180              # allow arming at any attitude
set runaway_takeoff_prevention = OFF
set pwr_on_arm_grace = 0
set rc_smoothing = OFF             # lower command latency
set pid_process_denom = 16
set gyro_hardware_lpf = NORMAL
set imu_dcm_kp = 2500              # accel/gyro fusion gain (default)
set cpu_late_limit_permille = 100  # tolerate the blocking I2C-read latency so it still arms

save
```

## After flashing + wiring

1. **Power the Pico first, then the FC** — resetting the FC mid-I2C-transaction can wedge
   the Pico's I2C slave (it clock-stretches forever). Clean order: Pico up, then FC.
2. **Calibrate the accelerometer** — with the rig connected and the model at rest (it serves
   a steady +1 g), run **Configurator → Setup → Calibrate Accelerometer**. This zeroes the
   accel trim for the emulator's scale. (ANGLE mode depends on it; ACRO does not.)
3. **Confirm detection** — Configurator Setup tab should show the gyro detected and the model
   level. If the gyro isn't found, recheck the I2C pull-ups and wiring (see HARDWARE.md), and
   that your target includes the MPU6050 I2C driver.

## Notes / gotchas

- **The accelerometer is ±16 g (2048 LSB/g)** and the gyro is ±2000 dps — Betaflight defaults.
  If your target configures the accel at a different full scale, ANGLE leveling will misbehave
  (the emulator serves at 2048 LSB/g).
- **ANGLE vs ACRO:** with `aux 1 ...` (ANGLE on AUX2) the sticks command a tilt *angle* and
  the craft self-levels on release. Drop that `aux` line to fly ACRO (sticks = rate).
- **`cpu_late_limit_permille`** is raised because the FC blocks on each I2C gyro read; at a
  fast loop that trips the default 1 % "system load" arming guard. 100 ‰ (10 %) lets it arm.
- The Configurator's CLI blocks gyro calibration and silences MSP while open — **leave the CLI
  (or reboot the FC) before trying to fly.**
