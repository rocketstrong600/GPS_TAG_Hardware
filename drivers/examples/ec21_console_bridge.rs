//! Passive UART-to-RTT console bridge for observing Quectel EC21-AU boot logs (`115200 8N1`)
//! on the STM32F412RG without sending AT commands or entering CMUX.
//!
//! Powers on the EC21-AU once via [`gps_tag_drivers::modem::ModemPins::power_on`], keeps `VBAT`
//! and the UART level-shifter enabled, and forwards every incoming line on `USART6` (`PC7`,
//! connected to EC21 `uart@78b1000` / `blsp1_uart3`) straight to `defmt-rtt`.
//!
//! Ideal for watching mainline Linux `earlycon` / `console=ttyMSM0,115200n8` boot logs while
//! RAM-booting test kernels over USB via `fastboot boot`.
//!
//! Run on the STM32F412RG board:
//! ```bash
//! cargo run -p gps-tag-drivers --example ec21_console_bridge
//! ```

#![no_std]
#![no_main]

use defmt::{info, warn};
use embassy_executor::Spawner;
use embassy_futures::select::{Either, select};
use embassy_time::{Duration, Timer};
use gps_tag_drivers::board;

use {defmt_rtt as _, panic_probe as _};

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    let mut b = board::init();
    board::spawn_debug_keepalive(&spawner);

    info!("Ensuring EC21-AU power + hardware RESET_N reboot and starting passive 115200 bps UART -> RTT bridge...");
    // 1) Turn VBAT on and pulse PWRKEY (turns an OFF module ON).
    // 2) Wait 1 s for PM8019 PON, then pulse hardware RESET_N for 300 ms so an already-ON
    //    or wedged module cleanly cold-reboots even with USB VBUS connected.
    b.modem_pins.power_on().await;
    Timer::after_millis(1000).await;
    b.modem_pins.reset.set_high();
    Timer::after_millis(300).await;
    b.modem_pins.reset.set_low();
    info!("EC21-AU VBAT + UART level-shifter active; streaming RX lines:");

    let mut line = [0u8; 160];
    let mut line_len = 0usize;
    let mut rx_buf = [0u8; 64];

    loop {
        let read_fut = b.modem_rx.read(&mut rx_buf);
        match select(read_fut, Timer::after(Duration::from_millis(100))).await {
            Either::First(Ok(0)) => {}
            Either::First(Ok(n)) => {
                for &byte in &rx_buf[..n] {
                    match byte {
                        b'\n' => {
                            flush_line(&line[..line_len]);
                            line_len = 0;
                        }
                        b'\r' => {}
                        0x20..=0x7e | b'\t' => {
                            if line_len < line.len() {
                                line[line_len] = byte;
                                line_len += 1;
                            }
                            if line_len == line.len() {
                                flush_line(&line[..line_len]);
                                line_len = 0;
                            }
                        }
                        _ => {}
                    }
                }
            }
            Either::First(Err(e)) => {
                warn!("USART6 RX error (recovering): {:?}", e);
            }
            Either::Second(()) => {
                if line_len > 0 {
                    flush_line(&line[..line_len]);
                    line_len = 0;
                }
                b.led.toggle();
            }
        }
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
