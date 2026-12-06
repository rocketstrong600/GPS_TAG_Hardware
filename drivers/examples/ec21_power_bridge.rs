//! EC21-AU power controller + passive UART-to-RTT console bridge for mainline Linux
//! bring-up on the STM32F412RG.
//!
//! Compared with `ec21_console_bridge`, power control is deterministic and host-driven:
//!
//! * On start the module is cold-booted: `VBAT` off long enough to fully discharge
//!   (3 s), `VBAT` on, then a single `PWRKEY` pulse. No `RESET_N` pulse, and no
//!   blind `PWRKEY` press that could toggle an already-running module off.
//! * The host sends commands through a mailbox in RAM, written over SWD while the
//!   firmware runs (see `tools/ec21-power.sh` in the EC21 project):
//!
//!   | `EC21_CMD` | Action                                               |
//!   |-----------:|------------------------------------------------------|
//!   | 1          | cold power cycle (`VBAT` off 3 s, on, `PWRKEY` pulse) |
//!   | 2          | power off (`VBAT` off)                               |
//!   | 3          | power on (`VBAT` on, `PWRKEY` pulse)                 |
//!   | 4          | `RESET_N` pulse (300 ms)                             |
//!   | 5          | `PWRKEY` pulse (750 ms)                              |
//!   | 6          | send `STM32 LINK TEST\r\n` on `USART6` (link check)  |
//!
//!   The firmware clears `EC21_CMD` and increments `EC21_ACK` when done. Entering
//!   Qualcomm EDL is then: hold `USB_BOOT` at 1.8 V and send command 1.
//! * The status LED blinks from its own task, so it shows the firmware is alive
//!   regardless of UART traffic.
//!
//! Run on the STM32F412RG board:
//! ```bash
//! cargo run -p gps-tag-drivers --example ec21_power_bridge
//! ```

#![no_std]
#![no_main]

use core::sync::atomic::{AtomicU32, Ordering};

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_stm32::gpio::Output;
use embassy_time::{Duration, Timer};
use gps_tag_drivers::board;
use gps_tag_drivers::modem::ModemPins;

use {defmt_rtt as _, panic_probe as _};

/// Command mailbox written by the host over SWD.
#[unsafe(no_mangle)]
pub static EC21_CMD: AtomicU32 = AtomicU32::new(0);
/// Incremented after each completed command.
#[unsafe(no_mangle)]
pub static EC21_ACK: AtomicU32 = AtomicU32::new(0);

const VBAT_OFF: Duration = Duration::from_secs(3);
const VBAT_SETTLE: Duration = Duration::from_millis(250);
const PWRKEY_PULSE: Duration = Duration::from_millis(750);
const RESET_PULSE: Duration = Duration::from_millis(300);

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    let b = board::init();
    board::spawn_debug_keepalive(&spawner);
    if let Ok(token) = blink_task(b.led) {
        spawner.spawn(token);
    }

    let mut pins = b.modem_pins;
    info!("EC21 power bridge: cold boot");
    cold_cycle(&mut pins).await;
    info!("EC21 powered; streaming RX lines; commands via EC21_CMD");

    let mut modem_rx = b.modem_rx;
    let mut modem_tx = b.modem_tx;
    let mut line = [0u8; 160];
    let mut line_len = 0usize;
    let mut rx_buf = [0u8; 64];

    loop {
        let cmd = EC21_CMD.swap(0, Ordering::AcqRel);
        if cmd == 6 {
            info!("cmd: UART link test");
            if let Err(e) = modem_tx.write(b"STM32 LINK TEST\r\n").await {
                warn!("USART6 TX failed: {:?}", e);
            }
            EC21_ACK.fetch_add(1, Ordering::AcqRel);
        } else if cmd != 0 {
            run_command(&mut pins, cmd).await;
            EC21_ACK.fetch_add(1, Ordering::AcqRel);
        }

        match select(modem_rx.read(&mut rx_buf), Timer::after(Duration::from_millis(20))).await {
            Either::First(Ok(n)) if n > 0 => {
                for &byte in &rx_buf[..n] {
                    match byte {
                        b'\n' => {
                            flush_line(&line[..line_len]);
                            line_len = 0;
                        }
                        b'\r' => {}
                        0x20..=0x7e | b'\t' => {
                            line[line_len] = byte;
                            line_len += 1;
                            if line_len == line.len() {
                                flush_line(&line[..line_len]);
                                line_len = 0;
                            }
                        }
                        _ => {}
                    }
                }
            }
            // Nothing read or a line error (framing while the module powers up):
            // pause briefly so the loop can never spin and starve other tasks.
            Either::First(Ok(_)) => Timer::after_millis(5).await,
            Either::First(Err(e)) => {
                warn!("USART6 RX error (recovering): {:?}", e);
                Timer::after_millis(5).await;
            }
            Either::Second(()) => {
                if line_len > 0 {
                    flush_line(&line[..line_len]);
                    line_len = 0;
                }
            }
        }
    }
}

async fn run_command(pins: &mut ModemPins, cmd: u32) {
    match cmd {
        1 => {
            info!("cmd: cold power cycle");
            cold_cycle(pins).await;
        }
        2 => {
            info!("cmd: power off");
            pins.power_off();
        }
        3 => {
            info!("cmd: power on");
            power_on(pins).await;
        }
        4 => {
            info!("cmd: RESET_N pulse");
            pins.reset.set_high();
            Timer::after(RESET_PULSE).await;
            pins.reset.set_low();
        }
        5 => {
            info!("cmd: PWRKEY pulse");
            pins.pwr_key.set_high();
            Timer::after(PWRKEY_PULSE).await;
            pins.pwr_key.set_low();
        }
        other => warn!("cmd: unknown {}", other),
    }
    info!("cmd {} done", cmd);
}

/// VBAT off long enough for the module to fully power down, then power on.
async fn cold_cycle(pins: &mut ModemPins) {
    pins.power_off();
    Timer::after(VBAT_OFF).await;
    power_on(pins).await;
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
async fn blink_task(mut led: Output<'static>) {
    loop {
        led.toggle();
        Timer::after_millis(500).await;
    }
}

fn flush_line(bytes: &[u8]) {
    if bytes.is_empty() {
        return;
    }
    if let Ok(s) = core::str::from_utf8(bytes) {
        info!("[EC21] {}", s);
    }
}
