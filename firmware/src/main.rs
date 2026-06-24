#![no_std]
#![no_main]

//! Betaflight HIL — RP2350 (Pico 2) flight-sim emulator.
//!
//! Emulates an MPU6050 (gyro + accel) I2C slave, decodes 4x motor PWM / ONESHOT125,
//! runs QUADX rigid-body physics, and serves it all to a REAL Betaflight flight
//! controller over I2C + GPIO — so the FC runs its real firmware and flies in a
//! simulated world, with no drone, no props, and no risk.
//!
//! The whole emulator lives in `scenario_quad_i2c.rs` (entry point) + `mpu6050.rs`
//! (the register model). A companion Go server bridges the Pico's USB telemetry and
//! the FC's MSP link to a browser flight view (see ../server, ../web).

use defmt_rtt as _;
use panic_probe as _;

use rp235x_hal as hal;

mod mpu6050;
mod scenario_quad_i2c;

/// Tell the RP2350 boot ROM this is a valid Arm-secure executable.
#[link_section = ".start_block"]
#[used]
pub static IMAGE_DEF: hal::block::ImageDef = hal::block::ImageDef::secure_exe();
