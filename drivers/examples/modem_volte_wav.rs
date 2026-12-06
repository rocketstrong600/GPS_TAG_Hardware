//! Demonstrates **VoLTE voice calls with mono 16-bit PCM `.wav` uplink playback** on the
//! Quectel EC21-AU using [`gps_tag_drivers::modem::voice`].
//!
//! 1. Boots the EC21-AU, verifies VoLTE (`+QCFG: "ims",1,1`), and brings up PPP IPv4 on `DLCI 2`.
//! 2. Either streams a mono 16-bit PCM `.wav` over HTTPS/PPP directly into EC21 flash
//!    `UFS:voice.wav` via [`gps_tag_drivers::modem::voice::fetch_wav_to_modem`] (when `WAV_URL`
//!    is `Some`), or synthesizes a 3-second test alert `.wav` and uploads it via
//!    [`gps_tag_drivers::modem::voice::upload_wav_bytes`].
//! 3. When `TARGET_NUMBER` is set, places a VoLTE call, waits for the remote party to pick up
//!    (`AT+CLCC`), plays `UFS:voice.wav` into the call uplink (`AT+QPSND`), and hangs up cleanly.
//!
//! Run on the STM32F412RG board:
//! ```bash
//! cargo run -p gps-tag-drivers --example modem_volte_wav
//! ```

#![no_std]
#![no_main]

use defmt::{error, info, warn};
use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use gps_tag_drivers::board;
use gps_tag_drivers::modem::https::{HttpsBuffers, TlsVerify};
use gps_tag_drivers::modem::voice::{self, DEFAULT_MAX_WAV_BYTES, DEFAULT_UFS_WAV_PATH};
use gps_tag_drivers::modem::{self, ppp};
use static_cell::StaticCell;

use {defmt_rtt as _, panic_probe as _};

const APN: &str = "mdata.net.au";

/// Optional HTTP/HTTPS URL serving a mono 16-bit PCM `.wav` (8–48 kHz).
/// Leave `None` to upload a locally synthesized 3-second alert tone `.wav` instead.
const WAV_URL: Option<&str> = None;

/// Phone number to call (e.g. `"+614xxxxxxxx"`). Leave empty `""` to test VoLTE status + WAV
/// upload without placing an actual phone call.
const TARGET_NUMBER: &str = "";

#[embassy_executor::main]
async fn main(spawner: Spawner) -> ! {
    let mut b = board::init();
    board::spawn_debug_keepalive(&spawner);

    let (mut client, mut ppp_ch) = modem::init(&spawner, &mut b.modem_pins, b.modem_tx, b.modem_rx)
        .await
        .expect("EC21-AU init failed");

    ppp::configure_apn(&mut client, APN)
        .await
        .expect("APN config failed");
    ppp::wait_for_lte_registration(&mut client, Duration::from_secs(45))
        .await
        .expect("LTE registration failed");

    match voice::configure_volte(&mut client).await {
        Ok(true) => info!("VoLTE ready (+QCFG: \"ims\",1,1)"),
        Ok(false) => warn!("VoLTE written to NVRAM; reboot board once to activate"),
        Err(e) => warn!("configure_volte failed: {:?}", e),
    }

    modem::dial_ppp(&mut ppp_ch).await.expect("PPP dial failed");
    let stack = ppp::start(&spawner, ppp_ch, b.rng.next_u64());
    let ip = ppp::wait_up(stack, Duration::from_secs(20))
        .await
        .expect("PPP IPv4 timeout");
    info!("PPP IPv4 up: {}", ip);

    static HTTPS_BUFS: StaticCell<HttpsBuffers> = StaticCell::new();
    let bufs = HTTPS_BUFS.init(HttpsBuffers::new());

    let wav_info = match WAV_URL {
        Some(url) => {
            info!("Streaming WAV over HTTPS/PPP -> {}", DEFAULT_UFS_WAV_PATH);
            voice::fetch_wav_to_modem(
                stack,
                bufs,
                b.rng.next_u64(),
                url,
                &[],
                TlsVerify::None,
                &mut client,
                DEFAULT_UFS_WAV_PATH,
                DEFAULT_MAX_WAV_BYTES,
            )
            .await
            .expect("WAV fetch/upload failed")
        }
        None => {
            // Synthesize a 3-second 8 kHz 16-bit mono pulsing alert WAV (48,044 bytes).
            const SAMPLE_RATE: u32 = 8_000;
            const NUM_SAMPLES: usize = 24_000; // 3.0 seconds
            static WAV_BUF: StaticCell<[u8; 44 + NUM_SAMPLES * 2]> = StaticCell::new();
            let wav = WAV_BUF.init([0u8; 44 + NUM_SAMPLES * 2]);

            let mut hdr = [0u8; 44];
            voice::write_wav_header(&mut hdr, SAMPLE_RATE, NUM_SAMPLES as u32);
            wav[..44].copy_from_slice(&hdr);

            for i in 0..NUM_SAMPLES {
                let t = (i as f32) / (SAMPLE_RATE as f32);
                // Alternating 440 Hz / 660 Hz / 880 Hz pulsing alert chime
                let freq = match (i / 2000) % 3 {
                    0 => 440.0,
                    1 => 660.0,
                    _ => 880.0,
                };
                let s = libm::sinf(2.0 * core::f32::consts::PI * freq * t);
                let sample = (s * 16_000.0) as i16;
                let off = 44 + i * 2;
                wav[off..off + 2].copy_from_slice(&sample.to_le_bytes());
            }

            info!(
                "Uploading synthesized 3 s alert WAV ({} bytes) -> {}",
                wav.len(),
                DEFAULT_UFS_WAV_PATH
            );
            voice::upload_wav_bytes(&mut client, DEFAULT_UFS_WAV_PATH, wav)
                .await
                .expect("WAV upload failed")
        }
    };

    info!("WAV ready on modem: {:?}", wav_info);

    if TARGET_NUMBER.is_empty() {
        info!("TARGET_NUMBER is empty — skipping live phone call (set TARGET_NUMBER to test).");
    } else {
        match voice::call_and_play_wav(
            &mut client,
            TARGET_NUMBER,
            DEFAULT_UFS_WAV_PATH,
            &wav_info,
            Duration::from_secs(35),
        )
        .await
        {
            Ok(outcome) => info!("VoLTE call complete: {:?}", outcome),
            Err(e) => error!("VoLTE call failed: {:?}", e),
        }
    }

    let _ = voice::delete_file(&mut client, DEFAULT_UFS_WAV_PATH).await;

    loop {
        b.led.toggle();
        Timer::after_secs(1).await;
    }
}
