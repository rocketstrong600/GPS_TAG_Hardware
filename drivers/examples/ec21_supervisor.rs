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
//! After `PowerOff` with `wake_on_nfc`, a phone writing the NFC tag powers
//! the EC21 back on. Hellos report why it last powered on.
//! The SWD mailbox of `ec21_power_bridge` (`EC21_CMD`/`EC21_ACK`, driven by
//! `tools/ec21-power.sh`) still works for bench control.
//!
//! ```bash
//! cargo run -p gps-tag-drivers --example ec21_supervisor
//! ```

#![no_std]
#![no_main]

use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, AtomicU8, AtomicU16, AtomicU32, Ordering};

use defmt::{info, warn};
use ec21_link::{Check, CheckConfig, Command, Down, ErrorCode, Event, ImuSample, LedMode, MotionPeak, PowerOn, Reply, Status, Up};
use ec21_link::{MAX_NOTES, MAX_STEPS, MAX_TUNE_NOTES, MAX_VOICES, Wave as LinkWave};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, Either3, select, select3};
use embassy_stm32::gpio::Output;
use embassy_stm32::i2c::{Config as I2cConfig, I2c};
use embassy_stm32::mode::Async;
use embassy_stm32::peripherals;
use embassy_stm32::time::khz;
use embassy_stm32::usart::{RingBufferedUartRx, UartTx};
use embassy_stm32::Peri;
use embassy_stm32::dma::{Channel as DmaChannel, Request as DmaRequest, TransferOptions, WritableRingBuffer};
use embassy_stm32::pac;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex as BlockingMutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Duration, Instant, Ticker, Timer, with_deadline, with_timeout};
use gps_tag_drivers::bmi160::{AccelOdr, AccelRange, BMI160_ADDR, Bmi160};
use gps_tag_drivers::board;
use gps_tag_drivers::buzzer::Buzzer;
use gps_tag_drivers::mixer::{self, Mixer, Wave};
use gps_tag_drivers::modem::ModemPins;
use gps_tag_drivers::st25dv::{self, DEFAULT_I2C_PASSWORD};
use heapless::Vec;
use static_cell::StaticCell;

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
/// After a power-off request, the EC21 counts as off once its AT port has
/// been silent this long (it answers every poll while it runs).
const OFF_SILENCE_MS: u32 = 8_000;
/// ...but never before this long after the request: the rest of Linux's
/// shutdown (unmount, remount read-only) takes a few seconds.
const OFF_MIN_MS: u32 = 20_000;
/// The EC21 counts as dead (powered itself off unasked, or wedged) when its
/// AT port has been silent this long; it is then cold-booted.
const DARK_MS: u32 = 300_000;
/// Motion guard sampling period.
const GUARD_PERIOD: Duration = Duration::from_millis(10);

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
/// The LED while the EC21 is off: a short blip shows the STM32 is alive.
const LED_OFF_MODE: LedMode = LedMode::Blink { on_ms: 20, off_ms: 4980 };
const LED_DEFAULT: LedMode = LedMode::Blink { on_ms: 500, off_ms: 500 };
/// true: the EC21 is off, so disarm the guards and suspend the IMU;
/// false: it is on again, so bring the IMU back.
static IMU_SLEEP: Signal<Mutex, bool> = Signal::new();
/// Wakes (or interrupts) the buzzer task when `TUNE` changes.
static BUZZER: Signal<Mutex, ()> = Signal::new();
static TUNE: BlockingMutex<Mutex, RefCell<Tune>> = BlockingMutex::new(RefCell::new(Tune::new()));
/// Buzzer loudness, 0-100.
static VOLUME: AtomicU8 = AtomicU8::new(100);
static POWER: Signal<Mutex, PowerCmd> = Signal::new();
/// Device commands and replies carry a request id: a reply that comes after
/// its command timed out must not answer the next one.
static NFC: Channel<Mutex, (u32, Command), 1> = Channel::new();
static IMU: Channel<Mutex, (u32, Command), 1> = Channel::new();
/// One reply slot per device task, so a late reply from one can never crowd
/// out the other's; a newer reply overwrites a stale one.
static NFC_REPLY: Signal<Mutex, (u32, Reply)> = Signal::new();
static IMU_REPLY: Signal<Mutex, (u32, Reply)> = Signal::new();
static DEVICE_SEQ: AtomicU32 = AtomicU32::new(0);
/// A power-off is pending: probe the EC21 with plain `AT` (answered by the
/// modem itself) instead of link traffic, so a forwarded command left
/// unanswered by the exiting daemon cannot look like the EC21 powering off.
static POWERING_OFF: AtomicBool = AtomicBool::new(false);

/// Milliseconds since boot, wrapping (compare with `since`).
static LAST_REQUEST_MS: AtomicU32 = AtomicU32::new(0);
static WATCHDOG_S: AtomicU16 = AtomicU16::new(0);
static WATCHDOG_FIRED: AtomicBool = AtomicBool::new(false);
/// The STM32 has cut the EC21's power: no link traffic, no events.
static EC21_OFF: AtomicBool = AtomicBool::new(false);
/// While off, power the EC21 on when a phone writes the NFC tag.
static WAKE_ON_NFC: AtomicBool = AtomicBool::new(false);
/// When the modem's AT port last sent anything (ms since boot, wrapping).
static LAST_AT_MS: AtomicU32 = AtomicU32::new(0);
/// A power-off or power-cycle request is pending.
static POWER_BUSY: AtomicBool = AtomicBool::new(false);
/// The NFC task runs; `NFC_WAKE_READY`: its RF-write interrupt is set up.
static NFC_PRESENT: AtomicBool = AtomicBool::new(false);
static NFC_WAKE_READY: AtomicBool = AtomicBool::new(false);
/// Why the EC21 last powered on (`PowerOn` as u8).
static POWER_ON: AtomicU8 = AtomicU8::new(PowerOn::Start as u8);

const _: () = assert!(MAX_VOICES == mixer::VOICES);

/// One step of a tune: what sounds (voice 0 only, unless the tune is mixed)
/// and for how long.
#[derive(Clone, Copy)]
struct Tone {
    freqs: [u16; MAX_VOICES],
    ms: u16,
}

impl Tone {
    fn single(freq_hz: u16, ms: u16) -> Self {
        let mut freqs = [0; MAX_VOICES];
        freqs[0] = freq_hz;
        Self { freqs, ms }
    }

    fn mixed(step: &ec21_link::Step) -> Self {
        let mut freqs = [0; MAX_VOICES];
        freqs[..step.freqs.len()].copy_from_slice(&step.freqs);
        Self { freqs, ms: step.ms }
    }
}

/// The tune the buzzer task plays; `generation` changes when it is replaced
/// or stopped.
struct Tune {
    steps: Vec<Tone, MAX_TUNE_NOTES>,
    /// Mixed (all voices, `wave`, on the ultrasonic carrier), or one voice
    /// as a plain PWM tone. (Not an `Option<Wave>`: an all-zero `Tune` stays
    /// in .bss rather than taking its size in flash as well.)
    mixed: bool,
    wave: Wave,
    /// Voices of a mixed tune (they share the volume equally).
    voices: u8,
    repeat: u8,
    generation: u32,
    playing: bool,
}

impl Tune {
    const fn new() -> Self {
        Self { steps: Vec::new(), mixed: false, wave: Wave::Square, voices: 1, repeat: 0, generation: 0, playing: false }
    }
}

/// Replaces the tune (`append`: extends the one playing, which must be of
/// the same kind) and wakes the buzzer task.
fn set_tune(steps: &[Tone], wave: Option<Wave>, voices: u8, repeat: u8, append: bool) -> Reply {
    let (r, new_tune) = TUNE.lock(|t| {
        let mut t = t.borrow_mut();
        let new_tune = !(append && t.playing);
        if new_tune {
            t.steps.clear();
            t.mixed = wave.is_some();
            t.wave = wave.unwrap_or(Wave::Square);
            t.voices = voices;
            t.repeat = repeat;
            t.generation = t.generation.wrapping_add(1);
        } else if t.mixed.then_some(t.wave) != wave {
            return (Reply::Error(ErrorCode::BadRequest), false);
        } else {
            t.voices = t.voices.max(voices);
        }
        if t.steps.extend_from_slice(steps).is_err() {
            return (Reply::Error(ErrorCode::BadRequest), new_tune);
        }
        t.playing = !t.steps.is_empty();
        (Reply::Ok, new_tune)
    });
    // An append extends the tune being played; only a new tune (or a stop)
    // interrupts the player.
    if new_tune {
        BUZZER.signal(());
    }
    r
}

#[derive(Clone, Copy)]
enum PowerCmd {
    Off { delay_ms: u32, wake_on_nfc: bool },
    Cycle(u32),
    /// Power on if off (NFC wake).
    Wake,
}

fn power_on_reason() -> PowerOn {
    match POWER_ON.load(Ordering::Relaxed) {
        x if x == PowerOn::Command as u8 => PowerOn::Command,
        x if x == PowerOn::Watchdog as u8 => PowerOn::Watchdog,
        x if x == PowerOn::Nfc as u8 => PowerOn::Nfc,
        x if x == PowerOn::Bench as u8 => PowerOn::Bench,
        _ => PowerOn::Start,
    }
}

/// Drops queued events, keeping replies in order.
fn drop_queued_events() {
    let mut keep: Vec<Up, 16> = Vec::new();
    while let Ok(m) = UP.try_receive() {
        if !matches!(m, Up::Event(_)) {
            let _ = keep.push(m);
        }
    }
    for m in keep {
        let _ = UP.try_send(m);
    }
}

/// Queues an event for the daemon; dropped while the EC21 is off or powering
/// off (nothing would take it, and it would hold up the power-off probing).
fn send_event(e: Event) {
    if !EC21_OFF.load(Ordering::Relaxed) && !POWERING_OFF.load(Ordering::Relaxed) {
        let _ = UP.try_send(Up::Event(e));
    }
}

fn now_ms() -> u32 {
    Instant::now().as_millis() as u32
}

/// Milliseconds since `t` (a `now_ms()` value), read now; a `t` stored after
/// the caller's last look at the clock counts as 0, not as a wrapped ~49 days.
fn since(t: u32) -> u32 {
    let d = now_ms().wrapping_sub(t);
    if d > u32::MAX / 2 { 0 } else { d }
}

fn status() -> Status {
    Status {
        uptime_s: Instant::now().as_secs() as u32,
        watchdog_s: WATCHDOG_S.load(Ordering::Relaxed),
        watchdog_fired: WATCHDOG_FIRED.load(Ordering::Relaxed),
        power_on: power_on_reason(),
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
    spawner.spawn(buzzer_task(b.buzzer, b.buzzer_dma).unwrap());
    spawner.spawn(rx_task(b.modem_rx).unwrap());
    spawner.spawn(tx_task(b.modem_tx).unwrap());

    let mut cfg = I2cConfig::default();
    cfg.frequency = khz(100);
    cfg.timeout = Duration::from_millis(20);
    let i2c = I2c::new_blocking(b.imu.i2c1, b.imu.scl, b.imu.sda, cfg);
    spawner.spawn(imu_task(Bmi160::new(i2c, BMI160_ADDR)).unwrap());
    spawner.spawn(nfc_task(b.nfc.scl, b.nfc.sda, b.nfc.exti10).unwrap());

    // Requests are handled one at a time; a repeated sequence number gets the
    // cached reply without running the command again.
    let mut last: Option<(u16, Reply)> = None;
    loop {
        let down = DOWN.receive().await;
        LAST_REQUEST_MS.store(now_ms(), Ordering::Relaxed);
        match down {
            Down::Hello { version } => {
                info!("daemon hello (link v{})", version);
                // A new daemon numbers its requests afresh.
                last = None;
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
        Command::Beep { freq_hz, ms } => set_tune(&[Tone::single(freq_hz, ms)], None, 1, 0, false),
        Command::Melody { notes, repeat, append } => {
            let steps: Vec<Tone, MAX_NOTES> = notes.iter().map(|n| Tone::single(n.freq_hz, n.ms)).collect();
            set_tune(&steps, None, 1, repeat, append)
        }
        Command::Mix { steps, wave, repeat, append } => {
            let voices = steps.iter().map(|s| s.freqs.len()).max().unwrap_or(1) as u8;
            let steps: Vec<Tone, MAX_STEPS> = steps.iter().map(Tone::mixed).collect();
            let wave = match wave {
                LinkWave::Square => Wave::Square,
                LinkWave::Triangle => Wave::Triangle,
                LinkWave::Sine => Wave::Sine,
            };
            set_tune(&steps, Some(wave), voices, repeat, append)
        }
        Command::BuzzerStop => set_tune(&[], None, 1, 0, false),
        Command::Volume { percent } => {
            VOLUME.store(percent.min(100), Ordering::Relaxed);
            Reply::Ok
        }
        Command::Watchdog { timeout_s } => {
            WATCHDOG_S.store(timeout_s, Ordering::Relaxed);
            Reply::Ok
        }
        Command::PowerOff { delay_ms, wake_on_nfc } => {
            if wake_on_nfc && !NFC_WAKE_READY.load(Ordering::Relaxed) {
                // Nothing could power the EC21 back on.
                Reply::Error(ErrorCode::Device)
            } else if POWER_BUSY.swap(true, Ordering::AcqRel) {
                Reply::Error(ErrorCode::Busy)
            } else {
                // At once, not when the power task picks it up: the link must
                // not send another forwarded poll after this reply. Queued
                // events go too (nothing will take them); replies stay.
                POWERING_OFF.store(true, Ordering::Release);
                drop_queued_events();
                POWER.signal(PowerCmd::Off { delay_ms, wake_on_nfc });
                Reply::Ok
            }
        }
        Command::PowerCycle { delay_ms } => {
            if POWER_BUSY.swap(true, Ordering::AcqRel) {
                Reply::Error(ErrorCode::Busy)
            } else {
                POWER.signal(PowerCmd::Cycle(delay_ms));
                Reply::Ok
            }
        }
        Command::NfcInfo | Command::NfcRead { .. } | Command::NfcWrite { .. } if !NFC_PRESENT.load(Ordering::Relaxed) => {
            Reply::Error(ErrorCode::Device)
        }
        c @ (Command::NfcInfo | Command::NfcRead { .. } | Command::NfcWrite { .. }) => device(&NFC, &NFC_REPLY, c).await,
        c @ (Command::ImuRead | Command::ImuGuard { .. }) => device(&IMU, &IMU_REPLY, c).await,
    }
}

/// Passes a command to a device task and waits for its reply.
async fn device(chan: &Channel<Mutex, (u32, Command), 1>, reply: &Signal<Mutex, (u32, Reply)>, c: Command) -> Reply {
    reply.reset();
    let id = DEVICE_SEQ.fetch_add(1, Ordering::Relaxed);
    if chan.try_send((id, c)).is_err() {
        return Reply::Error(ErrorCode::Busy);
    }
    let deadline = Instant::now() + Duration::from_secs(2);
    loop {
        match with_deadline(deadline, reply.wait()).await {
            Ok((rid, r)) if rid == id => return r,
            Ok(_) => {} // late reply to an earlier command
            Err(_) => return Reply::Error(ErrorCode::Device),
        }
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
    LAST_AT_MS.store(now_ms(), Ordering::Relaxed);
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
        if EC21_OFF.load(Ordering::Relaxed) {
            // Nothing from before the power-off goes to the next boot.
            pending = None;
            Timer::after_millis(500).await;
            continue;
        }
        if LINK_RESET.swap(false, Ordering::Relaxed) {
            info!("link: waiting for the modem AT port");
            loop {
                if EC21_OFF.load(Ordering::Relaxed) {
                    break;
                }
                if at(&mut tx, b"AT\r").await == Some(true) {
                    break;
                }
                Timer::after(RETRY).await;
                LINK_RESET.store(false, Ordering::Relaxed);
            }
            if EC21_OFF.load(Ordering::Relaxed) {
                // Powered off while waiting: set the port up after power-on.
                LINK_RESET.store(true, Ordering::Relaxed);
                continue;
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
        // Powering off: send what is queued (the power-off reply) while the
        // daemon still answers, then only probe that the EC21 is still on.
        // Once paused nothing queued can go anyway, and a forwarded poll the
        // exiting daemon leaves unanswered would look like the EC21 is off.
        if POWERING_OFF.load(Ordering::Relaxed)
            && (PAUSED.load(Ordering::Relaxed) || (pending.is_none() && UP.is_empty()))
        {
            let _ = at(&mut tx, b"AT\r").await;
            Timer::after_secs(1).await;
            continue;
        }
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
                // keeping) and try again shortly (a paused poll already
                // waited).
                if msg != Up::Poll && !(POWERING_OFF.load(Ordering::Relaxed) && matches!(msg, Up::Event(_))) {
                    pending = Some(msg);
                }
                if !paused {
                    Timer::after(RETRY).await;
                }
            }
            None => {
                warn!("link: no AT response; resetting");
                if msg != Up::Poll && !(POWERING_OFF.load(Ordering::Relaxed) && matches!(msg, Up::Event(_))) {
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
    cold_cycle(&mut pins, PowerOn::Start).await;
    // A pending power-off: when it was armed, its deadline, and NFC wake.
    let mut off: Option<(u32, u32, bool)> = None;
    loop {
        Timer::after_millis(100).await;

        // Bench control over SWD.
        let cmd = EC21_CMD.swap(0, Ordering::AcqRel);
        if cmd != 0 {
            match cmd {
                1 => cold_cycle(&mut pins, PowerOn::Bench).await,
                2 => power_off(&mut pins, false),
                3 => power_on(&mut pins, PowerOn::Bench).await,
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
                PowerCmd::Off { delay_ms, wake_on_nfc } => {
                    info!("EC21: power off within {} ms (wake on NFC: {})", delay_ms, wake_on_nfc);
                    WATCHDOG_S.store(0, Ordering::Relaxed);
                    POWERING_OFF.store(true, Ordering::Relaxed);
                    off = Some((now_ms(), delay_ms, wake_on_nfc));
                }
                PowerCmd::Cycle(delay) => {
                    Timer::after_millis(u64::from(delay)).await;
                    info!("EC21: power cycle");
                    cold_cycle(&mut pins, PowerOn::Command).await;
                    POWER_BUSY.store(false, Ordering::Release);
                }
                PowerCmd::Wake if EC21_OFF.load(Ordering::Relaxed) => {
                    info!("EC21: NFC wake");
                    power_on(&mut pins, PowerOn::Nfc).await;
                }
                PowerCmd::Wake => {}
            }
        }

        // Cut the supply once the EC21 has powered itself off (its AT port
        // went quiet), or at the deadline at the latest.
        if let Some((armed, deadline, wake)) = off {
            let elapsed = since(armed);
            let quiet = since(LAST_AT_MS.load(Ordering::Relaxed));
            if elapsed >= deadline || (elapsed >= OFF_MIN_MS.min(deadline) && quiet >= OFF_SILENCE_MS.min(deadline)) {
                info!("EC21: power off ({} ms after the request, AT quiet {} ms)", elapsed, quiet);
                power_off(&mut pins, wake);
                off = None;
                POWER_BUSY.store(false, Ordering::Release);
            }
            continue;
        }

        if EC21_OFF.load(Ordering::Relaxed) {
            continue;
        }
        let wd = WATCHDOG_S.load(Ordering::Relaxed);
        if wd != 0 && since(LAST_REQUEST_MS.load(Ordering::Relaxed)) > u32::from(wd) * 1000 {
            warn!("watchdog: no request for {} s; power-cycling the EC21", wd);
            WATCHDOG_FIRED.store(true, Ordering::Relaxed);
            cold_cycle(&mut pins, PowerOn::Watchdog).await;
        } else if since(LAST_AT_MS.load(Ordering::Relaxed)) > DARK_MS {
            // Off without telling us (a failed power-off request) or wedged:
            // never leave the box dark.
            warn!("EC21 silent for {} s; cold-booting it", DARK_MS / 1000);
            WATCHDOG_FIRED.store(true, Ordering::Relaxed);
            cold_cycle(&mut pins, PowerOn::Watchdog).await;
        }
    }
}

/// Cuts the EC21's power and stops driving its pins (an unpowered module
/// must not be fed through its UART).
fn power_off(pins: &mut ModemPins, wake_on_nfc: bool) {
    EC21_OFF.store(true, Ordering::Relaxed);
    POWERING_OFF.store(false, Ordering::Relaxed);
    // Nothing queued for this session reaches the next one.
    while UP.try_receive().is_ok() {}
    WAKE_ON_NFC.store(wake_on_nfc, Ordering::Relaxed);
    WATCHDOG_S.store(0, Ordering::Relaxed);
    pins.power_off();
    pins.uart_enable.set_low();
    // Save the battery while waiting: no heartbeat blinking, no IMU polling.
    LED.signal(LED_OFF_MODE);
    IMU_SLEEP.signal(true);
}

async fn cold_cycle(pins: &mut ModemPins, reason: PowerOn) {
    pins.power_off();
    Timer::after(VBAT_OFF).await;
    power_on(pins, reason).await;
}

async fn power_on(pins: &mut ModemPins, reason: PowerOn) {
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
    POWER_ON.store(reason as u8, Ordering::Relaxed);
    WAKE_ON_NFC.store(false, Ordering::Relaxed);
    // A fresh boot: the game re-arms the watchdog once it runs (a timeout
    // shorter than the boot would otherwise cycle the EC21 forever), and the
    // new daemon's hello resumes the link.
    WATCHDOG_S.store(0, Ordering::Relaxed);
    PAUSED.store(false, Ordering::Relaxed);
    POWERING_OFF.store(false, Ordering::Relaxed);
    LAST_AT_MS.store(now_ms(), Ordering::Relaxed);
    EC21_OFF.store(false, Ordering::Relaxed);
    LAST_REQUEST_MS.store(now_ms(), Ordering::Relaxed);
    LINK_RESET.store(true, Ordering::Relaxed);
    LED.signal(LED_DEFAULT);
    IMU_SLEEP.signal(false);
}

#[embassy_executor::task]
async fn led_task(mut led: Output<'static>) {
    // Blinking slowly by default shows the firmware is alive.
    let mut mode = LED_DEFAULT;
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

/// Mixed tunes: the PWM carrier (ultrasonic), one sample per period.
const SAMPLE_HZ: u32 = 40_000;
/// Samples queued for the DMA: ~100 ms of slack for tasks that hold the
/// executor (the bit-banged NFC bus).
const RING: usize = 4096;
const CHUNK: usize = 256;
/// Fade at the edges of a mixed tune, where the duty moves between off and
/// its centre (a step there would click): 10 ms.
const FADE: u32 = SAMPLE_HZ / 100;

/// Walks the current tune, with its repeats.
struct Cursor {
    generation: u32,
    pass: u8,
    i: usize,
    /// The tune's voice count, as of the last step.
    voices: usize,
}

impl Cursor {
    /// The next step; `None` at the end; `Err` once the tune is replaced.
    fn next(&mut self) -> Result<Option<Tone>, ()> {
        TUNE.lock(|t| {
            let mut t = t.borrow_mut();
            if t.generation != self.generation {
                return Err(());
            }
            if self.i >= t.steps.len() && self.pass < t.repeat && !t.steps.is_empty() {
                self.pass += 1;
                self.i = 0;
            }
            let step = t.steps.get(self.i).copied();
            self.voices = usize::from(t.voices).clamp(1, MAX_VOICES);
            match step {
                Some(_) => self.i += 1,
                None => t.playing = false,
            }
            Ok(step)
        })
    }

    fn started(&self) -> bool {
        self.pass > 0 || self.i > 0
    }
}

enum Played {
    Done,
    /// A new tune or a stop.
    Interrupted,
}

#[embassy_executor::task]
async fn buzzer_task(mut buzzer: Buzzer<'static, peripherals::TIM3>, mut dma: (DmaChannel<'static>, DmaRequest)) {
    static SAMPLES: StaticCell<[u16; RING]> = StaticCell::new();
    let samples = SAMPLES.init([0; RING]);
    loop {
        BUZZER.wait().await;
        // Play the current tune; a change (new tune, stop) interrupts it,
        // even mid-note, and starts over with the new one.
        'tune: loop {
            let (generation, wave) = TUNE.lock(|t| {
                let t = t.borrow();
                (t.generation, t.mixed.then_some(t.wave))
            });
            let mut cursor = Cursor { generation, pass: 0, i: 0, voices: 1 };
            let played = match wave {
                None => play_tones(&mut buzzer, &mut cursor).await,
                Some(wave) => play_mixed(&mut buzzer, &mut dma, samples, &mut cursor, wave).await,
            };
            match played {
                Played::Interrupted => continue 'tune,
                Played::Done => {
                    buzzer.stop();
                    if cursor.started() {
                        send_event(Event::SoundDone);
                    }
                    break 'tune;
                }
            }
        }
    }
}

/// One voice, each step a plain PWM tone.
async fn play_tones(buzzer: &mut Buzzer<'static, peripherals::TIM3>, cursor: &mut Cursor) -> Played {
    loop {
        match cursor.next() {
            Err(()) => return Played::Interrupted,
            Ok(None) => return Played::Done,
            Ok(Some(t)) => {
                buzzer.set_duty(VOLUME.load(Ordering::Relaxed) / 2);
                let tone = buzzer.tone(u32::from(t.freqs[0]), u64::from(t.ms));
                if let Either::Second(()) = select(tone, BUZZER.wait()).await {
                    buzzer.stop();
                    return Played::Interrupted;
                }
            }
        }
    }
}

/// Produces a mixed tune's samples: fade in, the steps, fade out, then a
/// ring's worth of silence (so the music has fully played out of the DMA
/// ring when the last of it is queued).
struct MixSource<'c> {
    mixer: Mixer,
    cursor: &'c mut Cursor,
    mid: u32,
    /// Samples left in the current step.
    left: u32,
    /// Samples produced so far (for the fade in).
    made: u32,
    phase: MixPhase,
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum MixPhase {
    Music,
    FadeOut(u32),
    Silence(usize),
    Done,
}

impl MixSource<'_> {
    fn fill(&mut self, out: &mut [u16]) -> Result<(), ()> {
        let mut n = 0;
        while n < out.len() {
            match self.phase {
                MixPhase::Music if self.left == 0 => match self.cursor.next()? {
                    Some(t) => {
                        self.mixer.set_voices(&t.freqs[..self.cursor.voices], VOLUME.load(Ordering::Relaxed));
                        self.left = u32::from(t.ms) * (SAMPLE_HZ / 1000);
                    }
                    None => self.phase = MixPhase::FadeOut(FADE),
                },
                MixPhase::Music => {
                    let k = (self.left as usize).min(out.len() - n);
                    let block = &mut out[n..n + k];
                    self.mixer.fill(block);
                    for s in block {
                        if self.made >= FADE {
                            break;
                        }
                        *s = (u32::from(*s) * self.made / FADE) as u16;
                        self.made += 1;
                    }
                    n += k;
                    self.left -= k as u32;
                }
                MixPhase::FadeOut(0) => self.phase = MixPhase::Silence(RING),
                MixPhase::FadeOut(k) => {
                    out[n] = (self.mid * k / FADE) as u16;
                    n += 1;
                    self.phase = MixPhase::FadeOut(k - 1);
                }
                MixPhase::Silence(0) => self.phase = MixPhase::Done,
                MixPhase::Silence(z) => {
                    let k = z.min(out.len() - n);
                    out[n..n + k].fill(0);
                    n += k;
                    self.phase = MixPhase::Silence(z - k);
                }
                MixPhase::Done => {
                    out[n..].fill(0);
                    n = out.len();
                }
            }
        }
        Ok(())
    }
}

/// All voices summed: TIM3 runs at the ultrasonic carrier and DMA on its
/// update event writes the next duty sample into CCR1 each period.
async fn play_mixed(
    buzzer: &mut Buzzer<'static, peripherals::TIM3>,
    dma: &mut (DmaChannel<'static>, DmaRequest),
    samples: &mut [u16; RING],
    cursor: &mut Cursor,
    wave: Wave,
) -> Played {
    let top = buzzer.carrier(SAMPLE_HZ);
    let mut src = MixSource { mixer: Mixer::new(SAMPLE_HZ, top, wave), cursor, mid: top / 2, left: 0, made: 0, phase: MixPhase::Music };
    if src.fill(samples).is_err() {
        return Played::Interrupted;
    }
    let ccr1 = pac::TIM3.ccr(0).as_ptr() as *mut u16;
    // SAFETY: the DMA writes only TIM3's CCR1, from `samples`, and the ring
    // (whose drop stops the DMA) does not outlive this function.
    let mut ring = unsafe { WritableRingBuffer::new(dma.0.reborrow(), dma.1, ccr1, samples, TransferOptions::default()) };
    ring.start();
    pac::TIM3.dier().modify(|w| w.set_ude(true));
    let mut chunk = [0u16; CHUNK];
    let played = loop {
        if src.phase == MixPhase::Done {
            break Played::Done;
        }
        if src.fill(&mut chunk).is_err() {
            break Played::Interrupted;
        }
        match select(ring.write_exact(&chunk), BUZZER.wait()).await {
            Either::First(Ok(_)) => {}
            // The ring resets itself: a glitch, then it plays on.
            Either::First(Err(_)) => warn!("buzzer: sample underrun"),
            Either::Second(()) => break Played::Interrupted,
        }
    };
    pac::TIM3.dier().modify(|w| w.set_ude(false));
    drop(ring);
    buzzer.stop();
    played
}

/// One motion guard check: its configuration and trip state.
struct Guard {
    config: Option<CheckConfig>,
    over_since: Option<Instant>,
    window_end: Option<Instant>,
    peak: MotionPeak,
    /// Time and level of the last event.
    last: Option<(Instant, u8)>,
}

impl Guard {
    const fn new() -> Self {
        Self { config: None, over_since: None, window_end: None, peak: MotionPeak { level: 0, accel_mg: 0, gyro_dps: 0 }, last: None }
    }

    fn arm(&mut self, config: Option<CheckConfig>) {
        *self = Self::new();
        self.config = config.filter(|c| !c.levels.is_empty());
    }

    /// Highest level reached by these values.
    fn level(c: &CheckConfig, accel_mg: u16, gyro_dps: u16) -> Option<u8> {
        c.levels
            .iter()
            .rposition(|l| (l.accel_mg != 0 && accel_mg > l.accel_mg) || (l.gyro_dps != 0 && gyro_dps > l.gyro_dps))
            .map(|i| i as u8)
    }

    /// Feeds one sample; returns the peaks once the window after a trip closes.
    fn update(&mut self, accel_mg: u32, gyro_dps: u32) -> Option<MotionPeak> {
        let c = self.config.as_ref()?;
        let a = accel_mg.min(u16::MAX.into()) as u16;
        let g = gyro_dps.min(u16::MAX.into()) as u16;
        let now = Instant::now();
        if let Some(end) = self.window_end {
            self.peak.accel_mg = self.peak.accel_mg.max(a);
            self.peak.gyro_dps = self.peak.gyro_dps.max(g);
            if now < end {
                return None;
            }
            self.window_end = None;
            self.peak.level = Self::level(c, self.peak.accel_mg, self.peak.gyro_dps).unwrap_or(0);
            self.last = Some((now, self.peak.level));
            return Some(self.peak);
        }
        let Some(level) = Self::level(c, a, g) else {
            self.over_since = None;
            return None;
        };
        let since = *self.over_since.get_or_insert(now);
        if (now - since) + GUARD_PERIOD <= Duration::from_millis(c.debounce_ms.into()) {
            return None;
        }
        let allowed = self.last.is_none_or(|(t, l)| now - t >= Duration::from_millis(c.holdoff_ms.into()) || level > l);
        if allowed {
            self.window_end = Some(now + Duration::from_millis(c.window_ms.into()));
            self.peak = MotionPeak { level, accel_mg: a, gyro_dps: g };
            return self.update(accel_mg, gyro_dps);
        }
        None
    }
}

fn isqrt(v: u64) -> u32 {
    if v == 0 {
        return 0;
    }
    let mut x = v;
    let mut y = x.div_ceil(2);
    while y < x {
        x = y;
        y = (x + v / x) / 2;
    }
    x as u32
}

fn norm(v: [i64; 3]) -> u32 {
    isqrt(v.iter().map(|c| (c * c) as u64).sum())
}

#[embassy_executor::task]
async fn imu_task(mut imu: Bmi160<'static>) {
    let mut ok = imu.init(AccelRange::G16, AccelOdr::Hz200, true).await.is_ok();
    if !ok {
        warn!("BMI160 init failed; IMU requests will fail");
    }
    // At-rest reference for the move check: acceleration (mg) and gyro
    // offset (mdps).
    let mut rest_acc = [0i64; 3];
    let mut rest_gyr = [0i64; 3];
    let mut moved = Guard::new();
    let mut shock = Guard::new();
    let mut ticker = Ticker::every(GUARD_PERIOD);
    loop {
        let guarded = moved.config.is_some() || shock.config.is_some();
        let tick = async {
            if guarded {
                ticker.next().await
            } else {
                core::future::pending().await
            }
        };
        let woke = select3(IMU.receive(), tick, IMU_SLEEP.wait()).await;
        let cmd = match woke {
            Either3::First(c) => Some(c),
            Either3::Second(()) => None,
            Either3::Third(true) => {
                // The EC21 is off: nobody hears guard events, and its next
                // boot arms them again if it wants them.
                moved.arm(None);
                shock.arm(None);
                if imu.suspend().await.is_err() {
                    warn!("BMI160 suspend failed");
                }
                continue;
            }
            Either3::Third(false) => {
                ok = imu.init(AccelRange::G16, AccelOdr::Hz200, true).await.is_ok();
                if !ok {
                    warn!("BMI160 init failed after wake; IMU requests will fail");
                }
                ticker.reset();
                continue;
            }
        };
        if let Some((id, c)) = cmd {
            let reply = match c {
                _ if !ok => Reply::Error(ErrorCode::Device),
                Command::ImuRead => match imu.read_sample() {
                    Ok(s) => Reply::Imu(ImuSample {
                        accel_mg: s.acc_mg.map(|v| v.clamp(i16::MIN.into(), i16::MAX.into()) as i16),
                        gyro_ddps: s.gyr_mdps.map(|v| (v / 100).clamp(i16::MIN.into(), i16::MAX.into()) as i16),
                    }),
                    Err(_) => Reply::Error(ErrorCode::Device),
                },
                Command::ImuGuard { check: Check::Shock, config } => {
                    shock.arm(config);
                    Reply::Ok
                }
                Command::ImuGuard { check: Check::Move, config } => {
                    if config.is_none() {
                        moved.arm(None);
                        Reply::Ok
                    } else {
                        // Average 16 samples (80 ms) as the at-rest reference.
                        let mut acc = [0i64; 3];
                        let mut gyr = [0i64; 3];
                        let mut n = 0;
                        for _ in 0..16 {
                            if let Ok(s) = imu.read_sample() {
                                for k in 0..3 {
                                    acc[k] += i64::from(s.acc_mg[k]);
                                    gyr[k] += i64::from(s.gyr_mdps[k]);
                                }
                                n += 1;
                            }
                            Timer::after_millis(5).await;
                        }
                        if n == 0 {
                            Reply::Error(ErrorCode::Device)
                        } else {
                            rest_acc = acc.map(|v| v / n);
                            rest_gyr = gyr.map(|v| v / n);
                            moved.arm(config);
                            Reply::Ok
                        }
                    }
                }
                _ => Reply::Error(ErrorCode::Unsupported),
            };
            ticker.reset();
            IMU_REPLY.signal((id, reply));
            continue;
        }
        let Ok(s) = imu.read_sample() else { continue };
        let acc = s.acc_mg.map(i64::from);
        let gyr = s.gyr_mdps.map(i64::from);
        if moved.config.is_some() {
            let off_rest = norm([acc[0] - rest_acc[0], acc[1] - rest_acc[1], acc[2] - rest_acc[2]]);
            let rotation = norm([gyr[0] - rest_gyr[0], gyr[1] - rest_gyr[1], gyr[2] - rest_gyr[2]]) / 1000;
            if let Some(p) = moved.update(off_rest, rotation) {
                send_event(Event::Moved(p));
            }
        }
        if shock.config.is_some()
            && let Some(p) = shock.update(norm(acc).abs_diff(1000), norm(gyr) / 1000)
        {
            send_event(Event::Shock(p));
        }
    }
}

#[embassy_executor::task]
async fn nfc_task(
    scl: Peri<'static, peripherals::PC10>,
    sda: Peri<'static, peripherals::PC11>,
    mut exti10: Peri<'static, peripherals::EXTI10>,
) {
    // Bring-up can fail transiently (seen at power-on); without it there is no
    // NFC and no NFC wake, so keep trying.
    let mut pins = Some((scl, sda));
    let mut nfc = loop {
        // SAFETY: the pins of a failed attempt were dropped with its driver.
        let (scl, sda) = pins.take().unwrap_or_else(|| unsafe { (peripherals::PC10::steal(), peripherals::PC11::steal()) });
        if let Some(nfc) = st25dv::run_bringup_test(scl, sda).await {
            break nfc;
        }
        warn!("ST25DV not detected; retrying");
        Timer::after_secs(2).await;
    };
    for attempt in 1..=5 {
        match nfc.configure_gpo_rf_write(DEFAULT_I2C_PASSWORD) {
            Ok(()) => {
                NFC_WAKE_READY.store(true, Ordering::Relaxed);
                break;
            }
            Err(e) => warn!("ST25DV GPO setup failed ({}/5): {:?}", attempt, e),
        }
        Timer::after_millis(500).await;
    }
    NFC_PRESENT.store(true, Ordering::Relaxed);
    nfc.clear_pending_rf_write();
    loop {
        match select(NFC.receive(), nfc.wait_for_rf_write(&mut exti10)).await {
            Either::First((id, c)) => {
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
                // Latch an RF write whose interrupt came while this command ran.
                let _ = nfc.read_dynamic_status();
                NFC_REPLY.signal((id, reply));
            }
            Either::Second(Ok(())) => {
                nfc.clear_pending_rf_write();
                if EC21_OFF.load(Ordering::Relaxed) && WAKE_ON_NFC.load(Ordering::Relaxed) {
                    // Power on; the event waits in the queue until the link is up.
                    POWER.signal(PowerCmd::Wake);
                    let _ = UP.try_send(Up::Event(Event::NfcRfWrite));
                } else {
                    send_event(Event::NfcRfWrite);
                }
            }
            Either::Second(Err(e)) => {
                warn!("NFC RF-write wait failed: {:?}", e);
                Timer::after_millis(200).await;
            }
        }
    }
}
