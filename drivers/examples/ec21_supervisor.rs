//! STM32 supervisor for the EC21 running mainline Linux (`ec21-boardd`).
//!
//! The EC21 runs the game; this firmware powers it, watches it, and serves its
//! peripherals (buzzer, LED, BMI160 IMU, ST25DV NFC tag) over the `ec21-link`
//! protocol (see that crate for the transport):
//!
//! * STM32 -> EC21: `AT+QFOTADL="<frame>"` on `USART6` TX (an upward message,
//!   or a poll), which the modem's AT port forwards to `ec21-boardd`.
//! * EC21 -> STM32: the daemon's answer, `+QFOTADL: <frame>` before the `OK`.
//!
//! Other `USART6` RX lines (AT responses, modem URCs) are logged to RTT. When
//! the daemon pauses the link (it is stopping) the firmware polls every 2 s
//! until a daemon answers with its hello.
//!
//! Power: cold-boots the EC21 at start; `Watchdog` power-cycles it if no
//! request arrives in time; `PowerOff`/`PowerCycle` cut power after a delay.
//! The SWD mailbox of `ec21_power_bridge` (`EC21_CMD`/`EC21_ACK`, driven by
//! `tools/ec21-power.sh`) still works for bench control.
//!
//! ```bash
//! cargo run -p gps-tag-drivers --example ec21_supervisor
//! ```

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering};

use defmt::{info, warn};
use ec21_link::{Command, Down, ErrorCode, Event, ImuSample, LedMode, Note, Reply, Status, Up};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_stm32::exti::ExtiInput;
use embassy_stm32::gpio::Output;
use embassy_stm32::i2c::{Config as I2cConfig, I2c};
use embassy_stm32::mode::Async;
use embassy_stm32::peripherals;
use embassy_stm32::time::khz;
use embassy_stm32::usart::{RingBufferedUartRx, UartTx};
use embassy_stm32::Peri;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Timer, with_timeout};
use gps_tag_drivers::bmi160::{AccelOdr, AccelRange, AnyMotionConfig, BMI160_ADDR, Bmi160, IntLatch, IntPin};
use gps_tag_drivers::board;
use gps_tag_drivers::buzzer::Buzzer;
use gps_tag_drivers::modem::ModemPins;
use gps_tag_drivers::soft_i2c::SoftI2c;
use gps_tag_drivers::st25dv::{self, DEFAULT_I2C_PASSWORD, St25dv};
use heapless::Vec;

use {defmt_rtt as _, panic_probe as _};

/// SWD mailbox, as in `ec21_power_bridge` (see `tools/ec21-power.sh`).
#[unsafe(no_mangle)]
pub static EC21_CMD: AtomicU32 = AtomicU32::new(0);
#[unsafe(no_mangle)]
pub static EC21_ACK: AtomicU32 = AtomicU32::new(0);

const VBAT_OFF: Duration = Duration::from_secs(3);
const VBAT_SETTLE: Duration = Duration::from_millis(250);
const PWRKEY_PULSE: Duration = Duration::from_millis(750);
const RESET_PULSE: Duration = Duration::from_millis(300);
const AT_TIMEOUT: Duration = Duration::from_secs(3);
/// Between attempts while the modem's AT port or the daemon is not ready.
const RETRY: Duration = Duration::from_secs(2);
const MOTION_HOLDOFF: Duration = Duration::from_secs(1);
/// Downward frames only arrive in answers to upward ones, so the STM32 polls:
/// often while there is traffic, less when idle.
const POLL_ACTIVE: Duration = Duration::from_millis(50);
const POLL_IDLE: Duration = Duration::from_millis(250);
/// Traffic within this long counts as active.
const ACTIVE_FOR: Duration = Duration::from_secs(5);

type Mutex = CriticalSectionRawMutex;

/// Upward messages for the link transmitter.
static UP: Channel<Mutex, Up, 16> = Channel::new();
/// Downward messages from the link receiver.
static DOWN: Channel<Mutex, Down, 4> = Channel::new();
/// The last AT final result seen on RX.
static AT_RESULT: Signal<Mutex, bool> = Signal::new();
/// Set when the EC21 was power-cycled: the AT port needs setting up again.
static LINK_RESET: AtomicBool = AtomicBool::new(true);
/// A hello is due (coalesced: the daemon's repeated hellos while it cannot
/// hear us must not pile up as queued messages).
static HELLO_DUE: AtomicBool = AtomicBool::new(false);
/// The daemon is stopping: hold upward messages until its next hello.
static PAUSED: AtomicBool = AtomicBool::new(false);
/// The last exchange delivered a downward frame: poll again at once.
static GOT_DOWN: AtomicBool = AtomicBool::new(false);

static LED: Signal<Mutex, LedMode> = Signal::new();
static BUZZER: Signal<Mutex, Option<(Vec<Note, { ec21_link::MAX_NOTES }>, u8)>> = Signal::new();
static POWER: Signal<Mutex, PowerCmd> = Signal::new();
static NFC: Channel<Mutex, Command, 1> = Channel::new();
static IMU: Channel<Mutex, Command, 1> = Channel::new();
static DEVICE_REPLY: Channel<Mutex, Reply, 1> = Channel::new();

/// Milliseconds since boot, wrapping (compare with `wrapping_sub`).
static LAST_REQUEST_MS: AtomicU32 = AtomicU32::new(0);
static WATCHDOG_S: AtomicU16 = AtomicU16::new(0);
static WATCHDOG_FIRED: AtomicBool = AtomicBool::new(false);

#[derive(Clone, Copy)]
enum PowerCmd {
    Off(u32),
    Cycle(u32),
}

fn now_ms() -> u32 {
    Instant::now().as_millis() as u32
}

fn status() -> Status {
    Status {
        uptime_s: Instant::now().as_secs() as u32,
        watchdog_s: WATCHDOG_S.load(Ordering::Relaxed),
        watchdog_fired: WATCHDOG_FIRED.load(Ordering::Relaxed),
    }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    let b = board::init();
    board::spawn_debug_keepalive(&spawner);
    info!("EC21 supervisor (link v{})", ec21_link::VERSION);

    LAST_REQUEST_MS.store(now_ms(), Ordering::Relaxed);
    spawner.spawn(power_task(b.modem_pins).unwrap());
    spawner.spawn(led_task(b.led).unwrap());
    spawner.spawn(buzzer_task(b.buzzer).unwrap());
    spawner.spawn(rx_task(b.modem_rx).unwrap());
    spawner.spawn(tx_task(b.modem_tx).unwrap());

    let mut cfg = I2cConfig::default();
    cfg.frequency = khz(100);
    cfg.timeout = Duration::from_millis(20);
    let i2c = I2c::new_blocking(b.imu.i2c1, b.imu.scl, b.imu.sda, cfg);
    spawner.spawn(imu_task(Bmi160::new(i2c, BMI160_ADDR), b.imu.int1).unwrap());
    match st25dv::run_bringup_test(b.nfc.scl, b.nfc.sda).await {
        Some(nfc) => spawner.spawn(nfc_task(nfc, b.nfc.exti10).unwrap()),
        None => warn!("ST25DV not detected; NFC requests will fail"),
    }

    // Requests are handled one at a time; a repeated sequence number gets the
    // cached reply without running the command again.
    let mut last: Option<(u16, Reply)> = None;
    loop {
        let down = DOWN.receive().await;
        LAST_REQUEST_MS.store(now_ms(), Ordering::Relaxed);
        match down {
            Down::Hello { version } => {
                info!("daemon hello (link v{})", version);
                PAUSED.store(false, Ordering::Relaxed);
                HELLO_DUE.store(true, Ordering::Relaxed);
            }
            Down::Pause => {
                info!("daemon pausing the link");
                PAUSED.store(true, Ordering::Relaxed);
            }
            Down::Request { seq, command } => {
                let reply = match &last {
                    Some((s, r)) if *s == seq => r.clone(),
                    _ => execute(command).await,
                };
                last = Some((seq, reply.clone()));
                // Never block here: a full queue means the link is stalled; the
                // daemon retries and gets the cached reply.
                if UP.try_send(Up::Reply { seq, reply }).is_err() {
                    warn!("reply {} dropped (link stalled)", seq);
                }
            }
        }
    }
}

async fn execute(command: Command) -> Reply {
    match command {
        Command::Ping => Reply::Pong,
        Command::Status => Reply::Status(status()),
        Command::Led(mode) => {
            LED.signal(mode);
            Reply::Ok
        }
        Command::Beep { freq_hz, ms } => {
            let mut notes = Vec::new();
            let _ = notes.push(Note { freq_hz, ms });
            BUZZER.signal(Some((notes, 0)));
            Reply::Ok
        }
        Command::Melody { notes, repeat } => {
            BUZZER.signal(Some((notes, repeat)));
            Reply::Ok
        }
        Command::BuzzerStop => {
            BUZZER.signal(None);
            Reply::Ok
        }
        Command::Watchdog { timeout_s } => {
            WATCHDOG_S.store(timeout_s, Ordering::Relaxed);
            Reply::Ok
        }
        Command::PowerOff { delay_ms } => {
            POWER.signal(PowerCmd::Off(delay_ms));
            Reply::Ok
        }
        Command::PowerCycle { delay_ms } => {
            POWER.signal(PowerCmd::Cycle(delay_ms));
            Reply::Ok
        }
        c @ (Command::NfcInfo | Command::NfcRead { .. } | Command::NfcWrite { .. }) => device(&NFC, c).await,
        c @ (Command::ImuRead | Command::ImuMotion { .. }) => device(&IMU, c).await,
    }
}

/// Passes a command to a device task and waits for its reply.
async fn device(chan: &Channel<Mutex, Command, 1>, c: Command) -> Reply {
    if chan.try_send(c).is_err() {
        return Reply::Error(ErrorCode::Busy);
    }
    match with_timeout(Duration::from_secs(2), DEVICE_REPLY.receive()).await {
        Ok(r) => r,
        Err(_) => Reply::Error(ErrorCode::Device),
    }
}

/// Reads `USART6` lines: downward frames to `DOWN`, AT results to
/// `AT_RESULT`, the rest to RTT.
#[embassy_executor::task]
async fn rx_task(mut rx: RingBufferedUartRx<'static>) {
    let mut line: Vec<u8, 600> = Vec::new();
    let mut buf = [0u8; 64];
    loop {
        let n = match rx.read(&mut buf).await {
            Ok(n) => n,
            Err(e) => {
                warn!("USART6 RX error: {:?}", e);
                Timer::after_millis(5).await;
                continue;
            }
        };
        for &byte in &buf[..n] {
            match byte {
                b'\n' | b'\r' => {
                    if !line.is_empty() {
                        handle_line(&line).await;
                        line.clear();
                    }
                }
                _ => {
                    if line.push(byte).is_err() {
                        line.clear(); // overlong garbage
                    }
                }
            }
        }
    }
}

async fn handle_line(line: &[u8]) {
    if ec21_link::is_down_response(line) {
        match ec21_link::parse_down_response(line) {
            // Never block the receiver (it also delivers AT results); the
            // daemon retries dropped requests.
            Some(d) => {
                GOT_DOWN.store(true, Ordering::Relaxed);
                if DOWN.try_send(d).is_err() {
                    warn!("downward frame dropped (busy)");
                }
            }
            None => warn!("corrupt downward frame ({} bytes)", line.len()),
        }
        return;
    }
    match line {
        b"OK" => AT_RESULT.signal(true),
        b"ERROR" => AT_RESULT.signal(false),
        l if l.starts_with(b"+CME ERROR") => AT_RESULT.signal(false),
        b"RDY" => LINK_RESET.store(true, Ordering::Relaxed),
        l => {
            if let Ok(s) = core::str::from_utf8(l) {
                info!("[EC21] {}", s);
            }
        }
    }
}

/// Sends one AT command and waits for its final result (`None` on timeout).
async fn at(tx: &mut UartTx<'static, Async>, cmd: &[u8]) -> Option<bool> {
    AT_RESULT.reset();
    match with_timeout(Duration::from_millis(500), tx.write(cmd)).await {
        Ok(Ok(())) => {}
        Ok(Err(e)) => {
            warn!("USART6 TX error: {:?}", e);
            return None;
        }
        Err(_) => {
            warn!("USART6 TX stalled ({} bytes)", cmd.len());
            return None;
        }
    }
    with_timeout(AT_TIMEOUT, AT_RESULT.wait()).await.ok()
}

/// Sets up the modem's AT port (echo off, URCs off the UART), then sends
/// upward messages one at a time as `AT+QFOTADL`, retrying while the daemon is
/// not accepting them.
#[embassy_executor::task]
async fn tx_task(mut tx: UartTx<'static, Async>) {
    let mut pending: Option<Up> = None;
    let mut last_traffic = Instant::MIN;
    let mut cmd = [0u8; ec21_link::MAX_FRAME_CHARS + 32];
    loop {
        if LINK_RESET.swap(false, Ordering::Relaxed) {
            info!("link: waiting for the modem AT port");
            loop {
                if at(&mut tx, b"AT\r").await == Some(true) {
                    break;
                }
                Timer::after(RETRY).await;
                LINK_RESET.store(false, Ordering::Relaxed);
            }
            let _ = at(&mut tx, b"ATE0\r").await;
            let _ = at(&mut tx, b"AT+QURCCFG=\"urcport\",\"usbat\"\r").await;
            info!("link: AT port ready");
            // Announce ourselves; the daemon answers with its own hello.
            HELLO_DUE.store(true, Ordering::Relaxed);
        }
        // Paused (the daemon is going away): poll slowly. Until a daemon
        // registers again the modem's own +QFOTADL answers ERROR; the next
        // daemon answers with its hello, which resumes the link.
        let paused = PAUSED.load(Ordering::Relaxed);
        if paused {
            Timer::after(RETRY).await;
        }
        let msg = match pending.take() {
            // Keep what is pending for after the pause.
            p if paused => {
                pending = p;
                Up::Poll
            }
            Some(m) => m,
            None if HELLO_DUE.swap(false, Ordering::Relaxed) => {
                // The hello reports (and so clears) a watchdog power cycle.
                let status = status();
                WATCHDOG_FIRED.store(false, Ordering::Relaxed);
                Up::Hello { version: ec21_link::VERSION, status }
            }
            None if GOT_DOWN.swap(false, Ordering::Relaxed) => Up::Poll,
            None => {
                let wait = if last_traffic.elapsed() < ACTIVE_FOR { POLL_ACTIVE } else { POLL_IDLE };
                with_timeout(wait, UP.receive()).await.unwrap_or(Up::Poll)
            }
        };
        if msg != Up::Poll {
            last_traffic = Instant::now();
        }
        let n = match ec21_link::up_command(&msg, &mut cmd) {
            Ok(n) => n,
            Err(e) => {
                warn!("upward message not encodable: {:?}", e);
                continue;
            }
        };
        match at(&mut tx, &cmd[..n]).await {
            Some(true) => {
                if GOT_DOWN.load(Ordering::Relaxed) {
                    last_traffic = Instant::now();
                }
            }
            Some(false) => {
                // Rejected or no daemon yet: keep it (polls are not worth
                // keeping) and try again shortly.
                if msg != Up::Poll {
                    pending = Some(msg);
                }
                Timer::after(RETRY).await;
            }
            None => {
                warn!("link: no AT response; resetting");
                if msg != Up::Poll {
                    pending = Some(msg);
                }
                LINK_RESET.store(true, Ordering::Relaxed);
            }
        }
    }
}

#[embassy_executor::task]
async fn power_task(mut pins: ModemPins) {
    info!("EC21: cold boot");
    cold_cycle(&mut pins).await;
    loop {
        Timer::after_millis(100).await;

        // Bench control over SWD.
        let cmd = EC21_CMD.swap(0, Ordering::AcqRel);
        if cmd != 0 {
            match cmd {
                1 => cold_cycle(&mut pins).await,
                2 => pins.power_off(),
                3 => power_on(&mut pins).await,
                4 => {
                    pins.reset.set_high();
                    Timer::after(RESET_PULSE).await;
                    pins.reset.set_low();
                }
                5 => {
                    pins.pwr_key.set_high();
                    Timer::after(PWRKEY_PULSE).await;
                    pins.pwr_key.set_low();
                }
                other => warn!("SWD: unknown command {}", other),
            }
            EC21_ACK.fetch_add(1, Ordering::AcqRel);
        }

        if let Some(p) = POWER.try_take() {
            match p {
                PowerCmd::Off(delay) => {
                    Timer::after_millis(u64::from(delay)).await;
                    info!("EC21: power off");
                    pins.power_off();
                    WATCHDOG_S.store(0, Ordering::Relaxed);
                }
                PowerCmd::Cycle(delay) => {
                    Timer::after_millis(u64::from(delay)).await;
                    info!("EC21: power cycle");
                    cold_cycle(&mut pins).await;
                }
            }
        }

        let wd = WATCHDOG_S.load(Ordering::Relaxed);
        if wd != 0 && now_ms().wrapping_sub(LAST_REQUEST_MS.load(Ordering::Relaxed)) > u32::from(wd) * 1000 {
            warn!("watchdog: no request for {} s; power-cycling the EC21", wd);
            WATCHDOG_FIRED.store(true, Ordering::Relaxed);
            cold_cycle(&mut pins).await;
        }
    }
}

async fn cold_cycle(pins: &mut ModemPins) {
    pins.power_off();
    Timer::after(VBAT_OFF).await;
    power_on(pins).await;
    LAST_REQUEST_MS.store(now_ms(), Ordering::Relaxed);
    LINK_RESET.store(true, Ordering::Relaxed);
}

async fn power_on(pins: &mut ModemPins) {
    pins.uart_enable.set_high();
    pins.uart_dtr.set_low();
    pins.reset.set_low();
    pins.ap_ready.set_high();
    pins.wake.set_high();
    pins.batt.set_high();
    Timer::after(VBAT_SETTLE).await;
    pins.pwr_key.set_high();
    Timer::after(PWRKEY_PULSE).await;
    pins.pwr_key.set_low();
}

#[embassy_executor::task]
async fn led_task(mut led: Output<'static>) {
    // Blinking slowly by default shows the firmware is alive.
    let mut mode = LedMode::Blink { on_ms: 500, off_ms: 500 };
    loop {
        match mode {
            LedMode::Off => {
                led.set_low();
                mode = LED.wait().await;
            }
            LedMode::On => {
                led.set_high();
                mode = LED.wait().await;
            }
            LedMode::Blink { on_ms, off_ms } => {
                led.set_high();
                if let Ok(m) = with_timeout(Duration::from_millis(on_ms.max(10).into()), LED.wait()).await {
                    mode = m;
                    continue;
                }
                led.set_low();
                if let Ok(m) = with_timeout(Duration::from_millis(off_ms.max(10).into()), LED.wait()).await {
                    mode = m;
                }
            }
        }
    }
}

#[embassy_executor::task]
async fn buzzer_task(mut buzzer: Buzzer<'static, peripherals::TIM3>) {
    let mut next = None;
    loop {
        let cmd = match next.take() {
            Some(c) => c,
            None => BUZZER.wait().await,
        };
        let Some((notes, repeat)) = cmd else {
            buzzer.stop();
            continue;
        };
        // A new command (melody or stop) interrupts between notes.
        'play: for _ in 0..=repeat {
            for n in &notes {
                if BUZZER.signaled() {
                    next = Some(BUZZER.wait().await);
                    break 'play;
                }
                buzzer.tone(u32::from(n.freq_hz), u64::from(n.ms)).await;
            }
        }
        buzzer.stop();
    }
}

#[embassy_executor::task]
async fn imu_task(mut imu: Bmi160<'static>, mut int1: ExtiInput<'static, Async>) {
    let ok = imu.init(AccelRange::G4, AccelOdr::Hz50, true).await.is_ok()
        && imu.configure_int_pins(IntLatch::Ms320).is_ok();
    if !ok {
        warn!("BMI160 init failed; IMU requests will fail");
    }
    let mut last_motion = Instant::MIN;
    loop {
        match select(IMU.receive(), int1.wait_for_rising_edge()).await {
            Either::First(c) => {
                let reply = match c {
                    _ if !ok => Reply::Error(ErrorCode::Device),
                    Command::ImuRead => match imu.read_sample() {
                        Ok(s) => Reply::Imu(ImuSample {
                            accel_mg: s.acc_mg.map(|v| v.clamp(i16::MIN.into(), i16::MAX.into()) as i16),
                            gyro_ddps: s.gyr_mdps.map(|v| (v / 100).clamp(i16::MIN.into(), i16::MAX.into()) as i16),
                        }),
                        Err(_) => Reply::Error(ErrorCode::Device),
                    },
                    Command::ImuMotion { enable, threshold_mg } => {
                        let r = if enable {
                            imu.enable_any_motion(AnyMotionConfig { threshold_mg, duration_samples: 2, pin: IntPin::Int1 })
                        } else {
                            imu.disable_any_motion()
                        };
                        if r.is_ok() { Reply::Ok } else { Reply::Error(ErrorCode::Device) }
                    }
                    _ => Reply::Error(ErrorCode::Unsupported),
                };
                DEVICE_REPLY.send(reply).await;
            }
            Either::Second(()) => {
                let _ = imu.read_int_status();
                if last_motion.elapsed() >= MOTION_HOLDOFF {
                    last_motion = Instant::now();
                    let _ = UP.try_send(Up::Event(Event::Motion));
                }
            }
        }
    }
}

#[embassy_executor::task]
async fn nfc_task(mut nfc: St25dv<SoftI2c<'static>>, mut exti10: Peri<'static, peripherals::EXTI10>) {
    if let Err(e) = nfc.configure_gpo_rf_write(DEFAULT_I2C_PASSWORD) {
        warn!("ST25DV GPO setup failed: {:?}", e);
    }
    nfc.clear_pending_rf_write();
    loop {
        match select(NFC.receive(), nfc.wait_for_rf_write(&mut exti10)).await {
            Either::First(c) => {
                let reply = match c {
                    Command::NfcInfo => match nfc.read_device_info() {
                        Ok(i) => Reply::NfcInfo { uid: i.uid, mem_bytes: i.mem_bytes as u16 },
                        Err(_) => Reply::Error(ErrorCode::Device),
                    },
                    Command::NfcRead { addr, len } if usize::from(len) <= ec21_link::NFC_CHUNK => {
                        let mut data: Vec<u8, { ec21_link::NFC_CHUNK }> = Vec::new();
                        let _ = data.resize(usize::from(len), 0);
                        match nfc.read_user_memory(addr, &mut data) {
                            Ok(()) => Reply::NfcData(data),
                            Err(_) => Reply::Error(ErrorCode::Device),
                        }
                    }
                    Command::NfcWrite { addr, data } => match nfc.write_user_memory(addr, &data) {
                        Ok(()) => Reply::Ok,
                        Err(_) => Reply::Error(ErrorCode::Device),
                    },
                    _ => Reply::Error(ErrorCode::BadRequest),
                };
                DEVICE_REPLY.send(reply).await;
            }
            Either::Second(Ok(())) => {
                nfc.clear_pending_rf_write();
                let _ = UP.try_send(Up::Event(Event::NfcRfWrite));
            }
            Either::Second(Err(e)) => {
                warn!("NFC RF-write wait failed: {:?}", e);
                Timer::after_millis(200).await;
            }
        }
    }
}
