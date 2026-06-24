//! MPU6050 register file — I2C-slave emulation for the Betaflight flight-sim HIL.
//!
//! Same faithful-slave approach as `as5600.rs`: a register array + auto-incrementing
//! pointer, unknown registers read 0 (never NAK). Betaflight's `accgyro_mpu6050.c`
//! detects by reading WHO_AM_I (0x75 == 0x68), wakes the chip (PWR_MGMT_1), sets
//! sample-rate / DLPF / full-scale, then **burst-reads 14 bytes from 0x3B**
//! (accel[6] + temp[2] + gyro[6]). The model pushes live gyro/accel via the setters.
//!
//! Pure / host-testable: `rustc --edition 2021 --test src/mpu6050.rs -o /tmp/t && /tmp/t`

pub const ADDR: u8 = 0x68;

pub const REG_SMPLRT_DIV: u8 = 0x19;
pub const REG_CONFIG: u8 = 0x1A;
pub const REG_GYRO_CONFIG: u8 = 0x1B;
pub const REG_ACCEL_CONFIG: u8 = 0x1C;
pub const REG_ACCEL_XOUT_H: u8 = 0x3B; // accel[6] temp[2] gyro[6] are contiguous from here
pub const REG_GYRO_XOUT_H: u8 = 0x43;
pub const REG_PWR_MGMT_1: u8 = 0x6B;
pub const REG_WHO_AM_I: u8 = 0x75;

const NREGS: usize = 0x76; // cover WHO_AM_I at 0x75

pub struct Mpu6050 {
    regs: [u8; NREGS],
    pointer: u8,
}

#[inline]
fn put_be_i16(regs: &mut [u8; NREGS], base: u8, v: i16) {
    let u = v as u16;
    regs[base as usize] = (u >> 8) as u8;
    regs[base as usize + 1] = (u & 0xFF) as u8;
}

impl Mpu6050 {
    pub fn new() -> Self {
        let mut s = Self { regs: [0; NREGS], pointer: 0 };
        s.regs[REG_WHO_AM_I as usize] = 0x68; // identity — gates detection
        s.regs[REG_PWR_MGMT_1 as usize] = 0x40; // real chip powers up asleep; driver clears bit 6
        // BF's mpu6050FindRevision() reads the XA/YA/ZA offset regs (0x06..0x0b) and computes
        //   revision = (reg[0x0b]&1)<<2 | (reg[0x09]&1)<<1 | (reg[0x07]&1).
        // revision 0 (all-zero) -> failureMode(FAILURE_ACC_INCOMPATIBLE), which blink-loops BF
        // (SysTick still ticks, but the main loop/USB never runs and the gyro never registers).
        // Setting bit0 of YA_OFFS_L (0x09) yields revision 2 -> MPU_FULL_RESOLUTION (clean pass).
        s.regs[0x09] = 0x01;
        // INT_STATUS (0x3A) data-ready bit kept set: BF paces the loop off the GYRO_EXTI pin edge
        // (driven by the Pico's PIO clock), but if it polls INT_STATUS it must see "data ready".
        s.regs[0x3A] = 0x01;
        // a still craft: 1 g on Z (accel full-scale +/-2g => 16384 LSB/g), zero rates
        s.set_accel(0, 0, 16384);
        s.set_gyro(0, 0, 0);
        s
    }

    /// Push gyro rates (already in MPU LSB; +/-2000 dps full-scale => 16.4 LSB/dps).
    pub fn set_gyro(&mut self, x: i16, y: i16, z: i16) {
        put_be_i16(&mut self.regs, REG_GYRO_XOUT_H, x);
        put_be_i16(&mut self.regs, REG_GYRO_XOUT_H + 2, y);
        put_be_i16(&mut self.regs, REG_GYRO_XOUT_H + 4, z);
    }

    /// Push accel (MPU LSB; +/-2g full-scale => 16384 LSB/g).
    pub fn set_accel(&mut self, x: i16, y: i16, z: i16) {
        put_be_i16(&mut self.regs, REG_ACCEL_XOUT_H, x);
        put_be_i16(&mut self.regs, REG_ACCEL_XOUT_H + 2, y);
        put_be_i16(&mut self.regs, REG_ACCEL_XOUT_H + 4, z);
    }

    // --- I2C slave transaction interface (mirrors as5600.rs) ---

    /// Master write: first byte = register pointer; further bytes land in the
    /// (writable) config registers so the driver's init writes "stick" and read back.
    pub fn on_write(&mut self, data: &[u8]) {
        if let Some(&reg) = data.first() {
            self.pointer = reg;
            for &b in &data[1..] {
                if (self.pointer as usize) < NREGS && is_config(self.pointer) {
                    self.regs[self.pointer as usize] = b;
                }
                self.pointer = self.pointer.wrapping_add(1);
            }
        }
    }

    /// Master read: serve pointed register, auto-increment (burst reads rely on this).
    pub fn on_read(&mut self) -> u8 {
        let v = if (self.pointer as usize) < NREGS { self.regs[self.pointer as usize] } else { 0 };
        self.pointer = self.pointer.wrapping_add(1);
        v
    }
}

/// Only the config/clock registers are writable; data + WHO_AM_I are model/identity owned.
fn is_config(reg: u8) -> bool {
    matches!(reg, REG_SMPLRT_DIV | REG_CONFIG | REG_GYRO_CONFIG | REG_ACCEL_CONFIG | REG_PWR_MGMT_1 | 0x6A /*USER_CTRL*/ | 0x23 /*FIFO_EN*/ | 0x38 /*INT_ENABLE*/)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn whoami_gates_detection() {
        let mut s = Mpu6050::new();
        s.on_write(&[REG_WHO_AM_I]);
        assert_eq!(s.on_read(), 0x68);
    }

    #[test]
    fn burst_read_14_bytes_from_accel() {
        let mut s = Mpu6050::new();
        s.set_accel(0, 0, 16384);
        s.set_gyro(100, -200, 300);
        s.on_write(&[REG_ACCEL_XOUT_H]);
        let mut b = [0u8; 14];
        for x in b.iter_mut() {
            *x = s.on_read();
        }
        // accel Z = 16384 at bytes [4],[5]
        assert_eq!(((b[4] as u16) << 8 | b[5] as u16) as i16, 16384);
        // gyro starts at offset 8 (accel6 + temp2): X=100, Y=-200, Z=300
        assert_eq!(((b[8] as u16) << 8 | b[9] as u16) as i16, 100);
        assert_eq!(((b[10] as u16) << 8 | b[11] as u16) as i16, -200);
        assert_eq!(((b[12] as u16) << 8 | b[13] as u16) as i16, 300);
    }

    #[test]
    fn config_writes_stick_data_protected() {
        let mut s = Mpu6050::new();
        s.on_write(&[REG_GYRO_CONFIG, 0x18]); // +/-2000 dps
        s.on_write(&[REG_GYRO_CONFIG]);
        assert_eq!(s.on_read(), 0x18);
        // a write aimed at the gyro data registers must NOT corrupt them
        s.set_gyro(7, 7, 7);
        s.on_write(&[REG_GYRO_XOUT_H, 0xFF]);
        s.on_write(&[REG_GYRO_XOUT_H]);
        assert_eq!(s.on_read(), 0x00); // high byte of 7, unchanged by the write
    }

    #[test]
    fn unknown_registers_read_zero() {
        let mut s = Mpu6050::new();
        s.on_write(&[0x09]);
        assert_eq!(s.on_read(), 0);
    }
}
