//! Quad flight-sim scenario — MPU6050 **I2C** slave (the easy, reliable serve).
//!
//! Unlike the SPI MPU6000 serve (scenario_quad.rs), I2C lets the slave CLOCK-STRETCH: the RP2350
//! hardware I2C peripheral holds SCL low until core0 supplies the byte, so there is NO addr->data1
//! timing wall, no DMA park, no E13 — the register read is always faithful.
//!
//! **Two cores:**
//!   core0 = the hard-real-time HIL loop (UNCHANGED, proven): service I2C events (clock-stretched),
//!           drain the 4 PWM decoders, run the QUADX rate-physics into the MPU6050 register file.
//!           This must stay tight — BF reads the gyro at ~8 kHz; any extra latency here during a
//!           transaction trips BF's I2C timeout (detection NACKs). So nothing else lives on core0.
//!   core1 = USB-CDC observe/control for the web view, reading shared atomics core0 publishes. This
//!           is fully isolated from the I2C serve (the whole point — no probe-rs halts to watch a flight).
//!
//! USB-CDC line protocol (enumerates as /dev/tty.usbmodem* "Quad HIL"):
//!   host -> pico:  "R\n" reset   "G gx gy gz\n" inject a body-rate gust (deg/s, a disturbance)
//!   pico -> host (~100 Hz):  "S,<t_us>,qw,qx,qy,qz,gx,gy,gz,x,y,z,m0,m1,m2,m3\n"
//!     q = view attitude (integrated from the served body rates), g = gyro deg/s (= what BF reads),
//!     x/y/z = view world position (m), m = decoded PWM throttles 0..1.
//!
//! Wiring (needs SDA/SCL pull-ups): I2C0 SDA=GP0, SCL=GP1 <-> BF I2C bus (PB7/PB6). Motor PWM in on
//! GP3/GP4/GP2/GP13 (BF M1..M4). BF config: gyro_1_bustype=I2C.

use rp235x_hal as hal;
use hal::clocks::init_clocks_and_plls;
use hal::gpio::{FunctionPio1, Pins, PullDown};
use hal::multicore::{Multicore, Stack};
use hal::pio::{PIOBuilder, PIOExt, ShiftDirection};
use hal::usb::UsbBus;
use hal::{Sio, I2C};
use usb_device::bus::UsbBusAllocator;
use usb_device::device::{StringDescriptors, UsbDeviceBuilder, UsbVidPid};
use usbd_serial::SerialPort;
use core::fmt::Write as _;
use core::sync::atomic::{AtomicU32, Ordering};
use libm::sqrtf;

use crate::mpu6050::{Mpu6050, ADDR};

const XOSC_HZ: u32 = 12_000_000;
const DPS: f32 = 57.295_78; // rad/s -> deg/s
// view linear model (matches quad6dof constants) — for the 3D position only, not the BF serve.
const KF: f32 = 6.0;
const MASS: f32 = 0.65;
const G: f32 = 9.81;
const LIN_DRAG: f32 = 0.18;
// Per-axis sign of the gyro SERVED to BF [roll, pitch, yaw]. Tuned closed-loop on silicon so BF's
// rate loop is negative feedback (a wrong sign = runaway). Independent of the physics mix signs.
const GYRO_SIGN: [f32; 3] = [1.0, 1.0, 1.0];
// Per-axis sign of the ACCEL served to BF [x, y, z]. Critical for ANGLE mode: the accel and gyro are
// the SAME chip, so for BF's complementary filter to fuse them the accel-derived tilt must AGREE with
// the gyro-integrated tilt -> ACCEL_SIGN must equal GYRO_SIGN ([1,1,1] = true gravity-in-body). An
// inverted accel fights the gyro and the ANGLE loop diverges ("negative gain"). (A wrong [-1,-1,1]
// only ever appeared to work while the accel was 8x mis-scaled and BF was ignoring it.)
const ACCEL_SIGN: [f32; 3] = [1.0, 1.0, 1.0];
// --- environment physics (controllable from the web view) ---
// Turbulence: band-limited random wind torque buffeting the airframe -> perturbs the body rates so
// BF must actively reject it. TURB_TORQUE = peak angular accel (deg/s^2) at turbulence level 1.0.
const TURB_TORQUE: f32 = 900.0;
const TURB_DECAY: f32 = 0.985; // per-tick low-pass -> a few-Hz gust spectrum (not white noise)
const WIND_ACCEL: f32 = 4.0; // peak horizontal wind accel (m/s^2) at turbulence 1.0 -> visible drift
// Ground effect: rotor downwash off the floor adds lift below GE_Z metres, up to +GE_GAIN at z=0.
const GE_Z: f32 = 1.5;
const GE_GAIN: f32 = 0.5;

#[no_mangle]
pub static CAP_M: [AtomicU32; 4] =
    [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];
#[no_mangle]
pub static THR_M: [AtomicU32; 4] =
    [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)];

// probe-readable fallback: [0]=i2c writes [1]=i2c reads [2]=last pointer [3]=pwm pulses [4]=gyroX*10
#[no_mangle]
pub static mut DBG: [u32; 16] = [0; 16];

const DSHOT_PINS: [u8; 4] = [3, 4, 2, 13]; // SM0=BF M1, SM1=BF M2, SM2=BF M3, SM3=BF M4

// --- cross-core shared state (minimal): core1 (physics) writes the raw MPU6050 sensor register
//     values; core0 (the dedicated I2C serve) reads them and pushes them into the register file.
//     i16 stored as u32, atomic, no locks. Everything else (rates, attitude, position, control,
//     telemetry) is core1-local now, so core0 has nothing to do but answer I2C bytes fast. ---
struct Shared {
    gyro_raw: [AtomicU32; 3],  // (rate * GYRO_SIGN * 16.4) as i16
    accel_raw: [AtomicU32; 3], // (gravity_in_body * 16384) as i16
}
static SH: Shared = Shared {
    gyro_raw: [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(0)],
    accel_raw: [AtomicU32::new(0), AtomicU32::new(0), AtomicU32::new(2048)], // ~1 g on Z at rest (2048 LSB/g, +/-16g)
};
#[inline]
fn ldi(a: &AtomicU32) -> i16 { a.load(Ordering::Relaxed) as i16 }
#[inline]
fn sti(a: &AtomicU32, v: i16) { a.store(v as u32, Ordering::Relaxed) }
static CORE1_STACK: Stack<8192> = Stack::new();

// --- tiny quaternion helpers (view attitude only) ---
fn qmul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    [
        a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
        a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
        a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
        a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0],
    ]
}
fn q_rotate(q: [f32; 4], v: [f32; 3]) -> [f32; 3] { // body -> world
    let t = qmul(qmul(q, [0.0, v[0], v[1], v[2]]), [q[0], -q[1], -q[2], -q[3]]);
    [t[1], t[2], t[3]]
}

// non-blocking USB-CDC TX line buffer
struct Buf { d: [u8; 160], n: usize }
impl Buf {
    fn new() -> Self { Buf { d: [0; 160], n: 0 } }
    fn as_bytes(&self) -> &[u8] { &self.d[..self.n] }
}
impl core::fmt::Write for Buf {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let b = s.as_bytes();
        let k = (self.d.len() - self.n).min(b.len());
        self.d[self.n..self.n + k].copy_from_slice(&b[..k]);
        self.n += k;
        Ok(())
    }
}

// === core1: PWM decode + QUADX physics + USB-CDC observe/control. Publishes the served gyro/accel
//     register values into SH for core0 (which does nothing but answer I2C bytes fast). All flight
//     state and control are core1-local now. ===
fn core1_main(
    usb: hal::pac::USB,
    usb_dpram: hal::pac::USB_DPRAM,
    usb_clock: hal::clocks::UsbClock,
    mut resets: hal::pac::RESETS,
) -> ! {
    let usb_bus = UsbBusAllocator::new(UsbBus::new(usb, usb_dpram, usb_clock, true, &mut resets));
    let mut serial = SerialPort::new(&usb_bus);
    let mut usb_dev = UsbDeviceBuilder::new(&usb_bus, UsbVidPid(0x16c0, 0x27dd))
        .strings(&[StringDescriptors::default()
            .manufacturer("betaflight-hil")
            .product("Quad HIL")
            .serial_number("quad-i2c-1")])
        .unwrap()
        .device_class(usbd_serial::USB_CLASS_CDC)
        .build();
    let timer0 = unsafe { &*hal::pac::TIMER0::ptr() };
    let pio1r = unsafe { &*hal::pac::PIO1::ptr() };
    let now = || timer0.timerawl().read().bits();

    // flight state (core1-local)
    let mut thr = [0.0f32; 4];
    let mut roll_rate = 0.0f32;
    let mut pitch_rate = 0.0f32;
    let mut yaw_rate = 0.0f32;
    let mut q = [1.0f32, 0.0, 0.0, 0.0];
    let mut pos = [0.0f32, 0.0, 0.0]; // start on the ground (so the accel feels +1 g at rest)
    let mut vel = [0.0f32; 3];
    let mut rng: u32 = 0x1234_5678;
    let mut turb = [0.0f32; 3];
    let mut wind = [0.0f32; 2];
    let mut turb_level = 0.0f32;
    let mut ge_on = true;
    let mut last = now();
    let mut last_tx = now();
    let mut rxline = [0u8; 64];
    let mut rxn = 0usize;

    loop {
        // --- USB poll + control commands (all local now) ---
        if usb_dev.poll(&mut [&mut serial]) {
            let mut chunk = [0u8; 64];
            if let Ok(k) = serial.read(&mut chunk) {
                for &c in &chunk[..k] {
                    if c == b'\n' || c == b'\r' {
                        if rxn > 0 {
                            if let Ok(s) = core::str::from_utf8(&rxline[..rxn]) {
                                let mut it = s.split_whitespace();
                                match it.next() {
                                    Some("R") => { roll_rate=0.0; pitch_rate=0.0; yaw_rate=0.0; q=[1.0,0.0,0.0,0.0]; pos=[0.0,0.0,0.0]; vel=[0.0;3]; turb_level=0.0; }
                                    Some("G") => {
                                        let mut g = [0.0f32; 3];
                                        for v in g.iter_mut() { if let Some(x)=it.next().and_then(|s| s.parse::<f32>().ok()){*v=x;} }
                                        roll_rate += g[0]; pitch_rate += g[1]; yaw_rate += g[2];
                                    }
                                    Some("T") => { if let Some(x)=it.next().and_then(|s| s.parse::<f32>().ok()){ turb_level = x.clamp(0.0,1.0); } }
                                    Some("E") => { if let Some(x)=it.next().and_then(|s| s.parse::<u32>().ok()){ ge_on = x!=0; } }
                                    _ => {}
                                }
                            }
                            rxn = 0;
                        }
                    } else if rxn < rxline.len() { rxline[rxn]=c; rxn+=1; }
                }
            }
        }

        // --- drain the 4 motor PWM decoders -> thr (auto-detect PWM 1000-2000us / ONESHOT125 125-250us) ---
        for sm in 0..4usize {
            while (pio1r.fstat().read().rxempty().bits() & (1 << sm)) == 0 {
                let x = pio1r.rxf(sm).read().bits();
                let pulse_us = 0xFFFF_FFFFu32.wrapping_sub(x);
                let tt = if (800..=2200).contains(&pulse_us) { Some((pulse_us as f32 - 1000.0)/1000.0) }
                    else if (100..=300).contains(&pulse_us) { Some((pulse_us as f32 - 125.0)/125.0) }
                    else { None };
                if let Some(tt) = tt {
                    thr[sm] = tt.clamp(0.0, 1.0);
                    THR_M[sm].store(pulse_us, Ordering::Relaxed);
                    CAP_M[sm].fetch_add(1, Ordering::Relaxed);
                    unsafe { DBG[3] = DBG[3].wrapping_add(1); }
                }
            }
        }

        let t = now();
        // --- physics tick (8 kHz) ---
        let dt = t.wrapping_sub(last);
        if dt >= 125 {
            last = t;
            let dts = dt as f32 * 1e-6;
            let mut rnd = || { rng=rng.wrapping_mul(1_664_525).wrapping_add(1_013_904_223); (rng>>8) as f32/8_388_608.0 - 1.0 };
            if turb_level > 0.0 {
                let amp = TURB_TORQUE * turb_level;
                for a in turb.iter_mut() { *a = *a*TURB_DECAY + rnd()*amp*(1.0-TURB_DECAY); }
                let wamp = WIND_ACCEL * turb_level;
                for w in wind.iter_mut() { *w = *w*TURB_DECAY + rnd()*wamp*(1.0-TURB_DECAY); }
            } else { turb=[0.0;3]; wind=[0.0;2]; }
            let roll_t = -thr[0]-thr[1]+thr[2]+thr[3];
            let pitch_t = thr[0]-thr[1]+thr[2]-thr[3];
            let yaw_t = thr[0]-thr[1]-thr[2]+thr[3];
            roll_rate += (roll_t*800.0 + turb[0])*dts; roll_rate -= roll_rate*2.0*dts;
            pitch_rate += (pitch_t*800.0 + turb[1])*dts; pitch_rate -= pitch_rate*2.0*dts;
            yaw_rate += (yaw_t*400.0 + turb[2]*0.5)*dts; yaw_rate -= yaw_rate*1.0*dts;
            roll_rate = roll_rate.clamp(-2000.0,2000.0);
            pitch_rate = pitch_rate.clamp(-2000.0,2000.0);
            yaw_rate = yaw_rate.clamp(-2000.0,2000.0);
            // served gyro -> SH (core0 pushes it into the MPU6050 register file). GYRO_SIGN: see below.
            sti(&SH.gyro_raw[0], (roll_rate*GYRO_SIGN[0]*16.4) as i16);
            sti(&SH.gyro_raw[1], (pitch_rate*GYRO_SIGN[1]*16.4) as i16);
            sti(&SH.gyro_raw[2], (yaw_rate*GYRO_SIGN[2]*16.4) as i16);
            unsafe { DBG[4]=((roll_rate*10.0) as i32) as u32; DBG[5]=((pitch_rate*10.0) as i32) as u32; DBG[6]=((yaw_rate*10.0) as i32) as u32; }
            // attitude (integrated from the served rates) -> drives the view + the accel we serve
            let wq = [0.0, roll_rate/DPS, pitch_rate/DPS, yaw_rate/DPS];
            let dq = qmul(q, wq);
            for i in 0..4 { q[i] += 0.5*dq[i]*dts; }
            let nrm = sqrtf(q[0]*q[0]+q[1]*q[1]+q[2]*q[2]+q[3]*q[3]).max(1e-9);
            for x in q.iter_mut() { *x /= nrm; }
            // ground effect (+lift near floor) + linear dynamics (with wind drift)
            let thrust = thr[0]+thr[1]+thr[2]+thr[3];
            let ge = if ge_on { 1.0 + GE_GAIN*(1.0 - pos[2]/GE_Z).clamp(0.0,1.0) } else { 1.0 };
            let fw = q_rotate(q, [0.0,0.0,KF*thrust*ge]);
            let mut acc = [
                fw[0]/MASS - LIN_DRAG*vel[0]/MASS + wind[0],
                fw[1]/MASS - LIN_DRAG*vel[1]/MASS + wind[1],
                fw[2]/MASS - G - LIN_DRAG*vel[2]/MASS,
            ];
            // Ground normal force: while resting on the floor the ground pushes up (the craft can't
            // accelerate down through it), so the accelerometer feels +1 g, NOT free-fall (0 g). Without
            // this, "at rest" reads 0 g and BF's acc calibration / leveling reference is wrong.
            if pos[2] <= 0.0 && acc[2] < 0.0 { acc[2] = 0.0; }
            // Serve the REAL SPECIFIC FORCE, exactly as the physics: all non-gravitational force in
            // body frame = kinematic accel minus gravity. acc[] already includes the -G gravity term,
            // so add G back on z to remove gravity -> what the accelerometer actually feels (thrust +
            // drag + wind + ground reaction). accZ ~= 1 g at rest/hover, >1 g climbing, X/Y carry the
            // real lateral force. Scale 2048 LSB/g (BF runs the MPU acc at +/-16g).
            let qc = [q[0], -q[1], -q[2], -q[3]];
            let fb = q_rotate(qc, [acc[0], acc[1], acc[2] + G]);
            let s = 2048.0 / G;
            let cl = |v: f32| v.clamp(-32767.0, 32767.0) as i16;
            sti(&SH.accel_raw[0], cl(fb[0]*ACCEL_SIGN[0]*s));
            sti(&SH.accel_raw[1], cl(fb[1]*ACCEL_SIGN[1]*s));
            sti(&SH.accel_raw[2], cl(fb[2]*ACCEL_SIGN[2]*s));
            for i in 0..3 { vel[i] += acc[i]*dts; pos[i] += vel[i]*dts; }
            if pos[2] <= 0.0 { pos[2]=0.0; if vel[2]<0.0 { vel[2]=0.0; } }
        }

        // --- USB telemetry (100 Hz) from local state ---
        if t.wrapping_sub(last_tx) >= 10_000 {
            last_tx = t;
            let mut buf = Buf::new();
            let _ = write!(buf,
                "S,{},{:.4},{:.4},{:.4},{:.4},{:.1},{:.1},{:.1},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}\n",
                t, q[0], q[1], q[2], q[3], roll_rate, pitch_rate, yaw_rate,
                pos[0], pos[1], pos[2], thr[0], thr[1], thr[2], thr[3]);
            let _ = serial.write(buf.as_bytes());
        }
    }
}

#[hal::entry]
fn main() -> ! {
    let mut dp = hal::pac::Peripherals::take().unwrap();
    let mut watchdog = hal::Watchdog::new(dp.WATCHDOG);
    let clocks = init_clocks_and_plls(
        XOSC_HZ, dp.XOSC, dp.CLOCKS, dp.PLL_SYS, dp.PLL_USB, &mut dp.RESETS, &mut watchdog,
    )
    .unwrap();
    let mut sio = Sio::new(dp.SIO);
    let pins = Pins::new(dp.IO_BANK0, dp.PADS_BANK0, sio.gpio_bank0, &mut dp.RESETS);

    // --- I2C line connection self-test (runs once at boot, before the I2C peripheral is set up) ---
    // For each line, drive it as a plain SIO input and read its rest level under the internal
    // pull-down then the internal pull-up:
    //   pulldown=HIGH  -> an EXTERNAL pull-up is present and winning (line wired to a real pull-up)
    //   pulldown=LOW   -> NO external pull-up on this line (only ~50k internal would show; weak)
    //   pullup=LOW     -> the line is shorted to GND
    // Result -> DBG[13]: bit0=SDA(GP0) pulldown, bit1=SCL(GP1) pulldown, bit2=SDA pullup, bit3=SCL pullup.
    {
        let pads = unsafe { &*hal::pac::PADS_BANK0::ptr() };
        let iob = unsafe { &*hal::pac::IO_BANK0::ptr() };
        let sior = unsafe { &*hal::pac::SIO::ptr() };
        let settle = || { let mut d = 0u32; while d < 400_000 { unsafe { core::ptr::read_volatile(&d); } d = d.wrapping_add(1); } };
        let rd = |n: usize| -> bool { (sior.gpio_in().read().bits() >> n) & 1 == 1 };
        let mut r = 0u32;
        let mut dv = 0u32;
        for (bit, n) in [(0usize, 0usize), (1, 1)] { // (result bit, gpio number) for SDA=GP0, SCL=GP1
            iob.gpio(n).gpio_ctrl().modify(|_, w| unsafe { w.funcsel().bits(5) }); // SIO
            sior.gpio_oe_clr().write(|w| unsafe { w.bits(1 << n) });               // input
            // internal pull-DOWN
            pads.gpio(n).modify(|_, w| w.ie().set_bit().od().clear_bit().iso().clear_bit().pue().clear_bit().pde().set_bit());
            settle();
            if rd(n) { r |= 1 << bit; }
            // internal pull-UP
            pads.gpio(n).modify(|_, w| w.pue().set_bit().pde().clear_bit());
            settle();
            if rd(n) { r |= 1 << (bit + 2); }
            // --- self-validation: drive push-pull high then low, read back (no internal pulls) ---
            pads.gpio(n).modify(|_, w| w.pue().clear_bit().pde().clear_bit());
            sior.gpio_out_set().write(|w| unsafe { w.bits(1 << n) });
            sior.gpio_oe_set().write(|w| unsafe { w.bits(1 << n) }); // output
            settle();
            if rd(n) { dv |= 1 << bit; }        // driven HIGH read back high?
            sior.gpio_out_clr().write(|w| unsafe { w.bits(1 << n) });
            settle();
            if rd(n) { dv |= 1 << (bit + 2); }  // driven LOW read back high? (should be low)
            sior.gpio_oe_clr().write(|w| unsafe { w.bits(1 << n) }); // back to input
        }
        unsafe { DBG[13] = r; DBG[14] = dv; }
    }

    // --- MPU6050 I2C0 hardware slave (clock-stretched). External pull-ups required. ---
    // ADDR as u8 (not u16): HAL picks 7-bit vs 10-bit slave addressing from the address TYPE.
    let sda = pins.gpio0.reconfigure::<hal::gpio::FunctionI2c, hal::gpio::PullUp>();
    let scl = pins.gpio1.reconfigure::<hal::gpio::FunctionI2c, hal::gpio::PullUp>();
    // The HAL sets up slave mode + IC_SAR + enable for us; we keep the object alive (so the pins
    // and peripheral config stay) but DON'T use its per-byte event iterator. Instead core0 talks to
    // the I2C0 registers raw and PREFILLS the 16-deep TX FIFO on a read request, so BF's 14-byte
    // gyro burst clocks straight out of hardware with one stretch on the first byte (not 14). That
    // takes the firmware out of the per-byte loop without writing an I2C slave in PIO.
    let _i2c = I2C::new_peripheral_event_iterator(dp.I2C0, sda, scl, &mut dp.RESETS, ADDR);

    // --- four servo-PWM pulse-width decoders on PIO1 (BF M1..M4) ---
    // BF runs motors as analog PWM (DShot needs DMA that collides with the I2C gyro on this F411,
    // and bitbang won't init on this generic target). Each motor pin carries a 1000..2000 us HIGH
    // pulse at ~480 Hz. The PIO measures the HIGH time: PullDown keeps the line clean while BF
    // resets so we don't latch noise as a pulse.
    let _m1 = pins.gpio3.into_pull_type::<PullDown>().into_function::<FunctionPio1>();
    let _m2 = pins.gpio4.into_pull_type::<PullDown>().into_function::<FunctionPio1>();
    let _m3 = pins.gpio2.into_pull_type::<PullDown>().into_function::<FunctionPio1>();
    let _m4 = pins.gpio13.into_pull_type::<PullDown>().into_function::<FunctionPio1>();
    // Measure HIGH width: load x=0xFFFFFFFF, wait for a clean low->high edge, then decrement x once
    // per 2-cycle loop while the pin stays high. At 2 MHz PIO clock (1 us / loop) the captured value
    // is 0xFFFFFFFF - high_us, so high_us = !x.  push it; core0 converts to throttle.
    let cap_prog = pio::pio_asm!(
        ".wrap_target",
        "  mov x, !null",
        "  wait 0 pin 0",
        "  wait 1 pin 0",
        "hi:",
        "  jmp x-- cont",
        "cont:",
        "  jmp pin hi",
        "  mov isr, x",
        "  push noblock",
        ".wrap",
    );
    let (mut pio1, p1sm0, p1sm1, p1sm2, p1sm3) = dp.PIO1.split(&mut dp.RESETS);
    let cap_installed = pio1.install(&cap_prog.program).unwrap();
    macro_rules! build_dshot {
        ($prog:expr, $pin:expr, $sm:expr) => {{
            let (sm, _rx, _tx) = PIOBuilder::from_installed_program($prog)
                .in_pin_base($pin)
                .jmp_pin($pin)
                .in_shift_direction(ShiftDirection::Left)
                .autopush(false)
                .clock_divisor_fixed_point(75, 0) // 150 MHz / 75 = 2 MHz; 2-cycle loop = 1 us
                .build($sm);
            sm.start()
        }};
    }
    let _d0 = build_dshot!(unsafe { cap_installed.share() }, DSHOT_PINS[0], p1sm0);
    let _d1 = build_dshot!(unsafe { cap_installed.share() }, DSHOT_PINS[1], p1sm1);
    let _d2 = build_dshot!(unsafe { cap_installed.share() }, DSHOT_PINS[2], p1sm2);
    let _d3 = build_dshot!(cap_installed, DSHOT_PINS[3], p1sm3);
    // Keep the timer peripheral enabled (core1 reads it raw for physics/telemetry timing). The PIO
    // PWM decoders (_d0.._d3 above) stay alive for core1 to drain. core0 itself needs neither.
    let _timer = hal::Timer::new_timer0(dp.TIMER0, &mut dp.RESETS, &clocks);

    // --- launch core1: PWM decode + physics + USB. core0 is dedicated to the I2C serve below. ---
    let usb = dp.USB;
    let usb_dpram = dp.USB_DPRAM;
    let usb_clock = clocks.usb_clock;
    let resets = dp.RESETS;
    let mut mc = Multicore::new(&mut dp.PSM, &mut dp.PPB, &mut sio.fifo);
    let cores = mc.cores();
    let _ = cores[1].spawn(CORE1_STACK.take().unwrap(), move || {
        core1_main(usb, usb_dpram, usb_clock, resets)
    });

    let mut model = Mpu6050::new();
    // Raw access to the I2C0 slave peripheral (DW_apb_i2c). We poll IC_RAW_INTR_STAT / IC_STATUS and
    // drive IC_DATA_CMD directly so we can prefill the TX FIFO — the HAL only serves one byte per
    // event, which makes a 14-byte burst clock-stretch 14 times.
    let i2c0 = unsafe { &*hal::pac::I2C0::ptr() };
    defmt::info!("emulator up: MPU6050 I2C TX-FIFO-prefill serve on core0; PWM+physics+USB on core1");

    // Bus-line diagnostic: SIO reads the actual GP0(SDA)/GP1(SCL) pad levels even while they are in
    // I2C function. DBG[7] = sticky-OR (bits that ever went HIGH), DBG[8] = sticky-AND (bits that
    // ever went LOW read as 0). Per line: toggling => bit set in [7] and cleared in [8]; stuck-high
    // => set in both; stuck-low => clear in both. bit0 = SDA/GP0, bit1 = SCL/GP1.
    let sio = unsafe { &*hal::pac::SIO::ptr() };
    unsafe { DBG[8] = 0b11; }
    // edge/START diagnostic: DBG[10]=START conditions seen by the peripheral, DBG[11]=SCL(GP1) edges,
    // DBG[12]=SDA(GP0) edges. A line with ~0 edges is open (the other line's edges couple onto it but
    // won't clock); many edges on both but START=0 => the START (SDA fall while SCL high) never forms.
    let mut prev_lv = sio.gpio_in().read().bits() & 0b11;

    // On a read request, snapshot the physics ONCE and prefill the whole TX FIFO, so BF's 14-byte
    // burst clocks out of hardware with a single first-byte stretch (not 14). Speculatively
    // prefilling on the WRITE instead was tried and regresses detection (writing TX data during the
    // slave-receive phase trips a TX_ABRT/flush on this hardware) — the read-request stretch is
    // required for correct operation here.
    loop {
        let lv = sio.gpio_in().read().bits() & 0b11;
        // DBG[9] = sticky "lines ever differed" (1 = SDA != SCL seen => NOT shorted, i.e. swapped or
        // mis-decoding; 0 = always equal => the two lines are shorted together).
        unsafe {
            DBG[7] |= lv; DBG[8] &= lv; if lv == 0b01 || lv == 0b10 { DBG[9] = 1; }
            let changed = lv ^ prev_lv;
            if changed & 0b01 != 0 { DBG[12] = DBG[12].wrapping_add(1); } // SDA/GP0 edge
            if changed & 0b10 != 0 { DBG[11] = DBG[11].wrapping_add(1); } // SCL/GP1 edge
            prev_lv = lv;
        }
        let raw = i2c0.ic_raw_intr_stat().read();
        if raw.start_det().bit_is_set() {
            i2c0.ic_clr_start_det().read();
            unsafe { DBG[10] = DBG[10].wrapping_add(1); } // START conditions the peripheral recognized
        }

        // --- master is writing the register pointer (+ any config) -> drain the RX FIFO ---
        while i2c0.ic_status().read().rfne().bit_is_set() {
            let byte = i2c0.ic_data_cmd().read().dat().bits();
            model.on_write(&[byte]);
            unsafe { DBG[0] = DBG[0].wrapping_add(1); DBG[2] = byte as u32; }
        }

        // --- master requested a read -> snapshot once, then prefill the TX FIFO in one shot ---
        if raw.rd_req().bit_is_set() {
            model.set_gyro(ldi(&SH.gyro_raw[0]), ldi(&SH.gyro_raw[1]), ldi(&SH.gyro_raw[2]));
            model.set_accel(ldi(&SH.accel_raw[0]), ldi(&SH.accel_raw[1]), ldi(&SH.accel_raw[2]));
            while i2c0.ic_status().read().tfnf().bit_is_set() {
                let b = model.on_read();
                i2c0.ic_data_cmd().write(|w| unsafe { w.dat().bits(b) });
            }
            i2c0.ic_clr_rd_req().read();
            unsafe { DBG[1] = DBG[1].wrapping_add(1); }
        }

        // --- end-of-read / NACK: hardware auto-flushes the leftover prefill and flags these. ---
        if raw.tx_abrt().bit_is_set() { i2c0.ic_clr_tx_abrt().read(); }
        if raw.rx_done().bit_is_set() { i2c0.ic_clr_rx_done().read(); }
        if raw.stop_det().bit_is_set() { i2c0.ic_clr_stop_det().read(); }
    }
}
