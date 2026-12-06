//! VoLTE voice calls and mono PCM `.wav` uplink playback on the Quectel EC21-AU.
//!
//! Enables a complete server-to-phone-call pipeline over concurrent CMUX channels:
//! 1. **VoLTE provisioning:** [`volte_status`] / [`configure_volte`] verifies or enables IMS +
//!    VoLTE (`AT+QCFG="ims",1`, CID 2 `"ims"` APN, and MBN profile activation — verified on
//!    `EC21AUTFAR02A09M4G` on Telstra / ALDI Mobile Australia).
//! 2. **Stream `.wav` over HTTPS/PPP into EC21 `UFS:`:** [`fetch_wav_to_modem`]
//!    streams chunks directly from an HTTPS/HTTP response on `DLCI 2` into EC21 internal flash
//!    (`UFS:`, ~55 MB free) via `AT+QFOPEN` / `AT+QFWRITE` / `AT+QFCLOSE` on `DLCI 1` with
//!    minimal STM32 RAM usage. (`AT+QPSND` plays files from `UFS:`.)
//! 3. **Call, wait for pickup, play WAV into uplink, hang up:** [`call_and_play_wav`] dials
//!    `ATD<number>;`, monitors `AT+CLCC` (filtering strictly for `dir=0, mode=0` MO voice calls)
//!    until the remote party picks up (`stat=0`), injects the WAV into the call uplink via
//!    `AT+QPSND=1,"<file>",0,1,0`, waits for `+QPSND: 0` (or remote hangup), and hangs up via
//!    `AT+CHUP`.
//!
//! ## Supported WAV Format (EC21 Voice Uplink)
//! - Uncompressed PCM (`audio_format = 1`)
//! - **Mono** (`channels = 1`)
//! - **16-bit** signed little-endian (`bits_per_sample = 16`)
//! - **8–48 kHz** sample rate (8 kHz or 16 kHz recommended for VoLTE AMR-NB / AMR-WB)
//!
//! See `examples/modem_volte_wav.rs` for a runnable example.

#![allow(dead_code)]

use core::fmt::Write as _;

use atat::AtatCmd;
use atat::asynch::AtatClient;
use atat::heapless::String;
use defmt::{Format, info, warn};
use embassy_futures::select::{Either, select};
use embassy_net::Stack;
use embassy_net::dns::DnsSocket;
use embassy_net::tcp::client::TcpClient;
use embassy_time::{Duration, Instant, Timer, WithTimeout};
use embedded_io_async::{Read as _, Write as _};
use reqwless::request::RequestBuilder;

use super::cmux::{self, CmuxError};
use super::commands::{
    CloseFile, DeleteFile, HangupCall, NoResponse, OpenFile, StopPlaySound, Urc,
};
use super::https::{
    DEFAULT_TIMEOUT, HttpClient, HttpsBuffers, HttpsError, Method, TlsConfig, TlsVerify,
};

/// Maximum WAV file size streamed by [`fetch_wav_to_modem`] by default (~1 MB ≈ 64 s @ 8 kHz mono).
pub const DEFAULT_MAX_WAV_BYTES: usize = 1024 * 1024;
/// Default EC21 UFS audio path (`AT+QPSND` plays files from `UFS:`, ~55 MB available).
pub const DEFAULT_UFS_WAV_PATH: &str = "UFS:voice.wav";
/// Chunk size written per `AT+QFWRITE` transfer. Sent in paced 120-byte CMUX UIH sub-frames
/// (`SUBFRAME_BYTES` + `SUBFRAME_PACING`) so 2-wire UART without hardware RTS/CTS stays lossless
/// while achieving ~20–25 KB/s upload speed.
const UPLOAD_CHUNK_BYTES: usize = 1024;
const SUBFRAME_BYTES: usize = 120;
const SUBFRAME_PACING: Duration = Duration::from_millis(2);
/// Settle delay after callee picks up so VoLTE RTP media path and handset speaker are fully open
/// before audio playback begins (prevents clipping the first ~0.5–1 s of a message).
const POST_PICKUP_DELAY: Duration = Duration::from_millis(1200);
/// Tail drain delay after `+QPSND: 0` before hanging up (`AT+CHUP`) so audio still in the VoLTE
/// RTP jitter buffer finishes playing on the remote phone.
const POST_PLAY_DELAY: Duration = Duration::from_millis(400);

#[derive(Debug, Clone, Format)]
pub enum VoiceError {
    At(atat::Error),
    Cmux(CmuxError),
    Https(HttpsError),
    InvalidNumber,
    InvalidPath,
    InvalidWavFormat,
    FileTooLarge,
    UploadTimeout,
    TooManySubscribers,
}

impl From<atat::Error> for VoiceError {
    fn from(e: atat::Error) -> Self {
        Self::At(e)
    }
}

impl From<CmuxError> for VoiceError {
    fn from(e: CmuxError) -> Self {
        Self::Cmux(e)
    }
}

impl From<HttpsError> for VoiceError {
    fn from(e: HttpsError) -> Self {
        Self::Https(e)
    }
}

/// IMS / VoLTE state reported by `AT+QCFG="ims"`.
#[derive(Debug, Copy, Clone, Eq, PartialEq, Format)]
pub struct VolteStatus {
    /// Configured IMS mode (`0` = MBN default, `1` = enabled, `2` = disabled).
    pub ims_conf: u8,
    /// `true` when VoLTE IMS session is currently active (`volte_cap == 1`).
    pub volte_active: bool,
}

/// Validated mono 16-bit PCM WAV metadata returned by [`parse_wav_header`].
#[derive(Debug, Copy, Clone, Eq, PartialEq, Format)]
pub struct WavInfo {
    pub sample_rate: u32,
    pub channels: u16,
    pub bits_per_sample: u16,
    pub data_bytes: u32,
    pub duration_ms: u32,
}

/// Call state for an outgoing voice call (`dir = 0, mode = 0`) from `AT+CLCC`.
#[derive(Debug, Copy, Clone, Eq, PartialEq, Format)]
pub enum CallState {
    /// Call answered and audio path active (`stat = 0`).
    Active,
    Held,
    Dialing,
    /// Remote phone is ringing (`stat = 3`).
    Alerting,
    Incoming,
    Waiting,
    Other(u8),
}

impl CallState {
    fn from_raw(stat: u8) -> Self {
        match stat {
            0 => Self::Active,
            1 => Self::Held,
            2 => Self::Dialing,
            3 => Self::Alerting,
            4 => Self::Incoming,
            5 => Self::Waiting,
            other => Self::Other(other),
        }
    }
}

/// Result of [`call_and_play_wav`].
#[derive(Debug, Copy, Clone, Eq, PartialEq, Format)]
pub enum CallOutcome {
    /// Remote party picked up and the WAV played to completion.
    Played,
    /// Remote party picked up, playback started, and they hung up before the WAV finished.
    RemoteHangupDuringPlayback,
    /// Call was rejected, busy, or not answered before `ring_timeout`.
    NotAnswered,
}

/// Validates a RIFF/WAVE header for EC21-AU voice uplink playback:
/// uncompressed PCM (`format = 1`), mono (`channels = 1`), 16-bit, `8000..=48000` Hz.
pub fn parse_wav_header(buf: &[u8]) -> Result<WavInfo, VoiceError> {
    if buf.len() < 44 || &buf[0..4] != b"RIFF" || &buf[8..12] != b"WAVE" {
        return Err(VoiceError::InvalidWavFormat);
    }

    let mut pos = 12usize;
    let mut fmt_found = false;
    let mut audio_format = 0u16;
    let mut channels = 0u16;
    let mut sample_rate = 0u32;
    let mut bits_per_sample = 0u16;
    let mut data_bytes: Option<u32> = None;

    while pos + 8 <= buf.len() {
        let id = &buf[pos..pos + 4];
        let size = u32::from_le_bytes([buf[pos + 4], buf[pos + 5], buf[pos + 6], buf[pos + 7]]);
        let chunk_start = pos + 8;

        if id == b"fmt " {
            if size < 16 || chunk_start + 16 > buf.len() {
                return Err(VoiceError::InvalidWavFormat);
            }
            audio_format = u16::from_le_bytes([buf[chunk_start], buf[chunk_start + 1]]);
            channels = u16::from_le_bytes([buf[chunk_start + 2], buf[chunk_start + 3]]);
            sample_rate = u32::from_le_bytes([
                buf[chunk_start + 4],
                buf[chunk_start + 5],
                buf[chunk_start + 6],
                buf[chunk_start + 7],
            ]);
            bits_per_sample = u16::from_le_bytes([buf[chunk_start + 14], buf[chunk_start + 15]]);
            fmt_found = true;
        } else if id == b"data" {
            data_bytes = Some(size);
            if fmt_found {
                break;
            }
        }

        let padded = (size as usize).saturating_add((size as usize) & 1);
        pos = match chunk_start.checked_add(padded) {
            Some(next) => next,
            None => break,
        };
    }

    let data_bytes = data_bytes.ok_or(VoiceError::InvalidWavFormat)?;
    if !fmt_found
        || audio_format != 1
        || channels != 1
        || bits_per_sample != 16
        || !(8_000..=48_000).contains(&sample_rate)
    {
        return Err(VoiceError::InvalidWavFormat);
    }

    let bytes_per_sec = (sample_rate as u64) * (channels as u64) * ((bits_per_sample / 8) as u64);
    let duration_ms = ((data_bytes as u64).saturating_mul(1000) / bytes_per_sec) as u32;

    Ok(WavInfo {
        sample_rate,
        channels,
        bits_per_sample,
        data_bytes,
        duration_ms,
    })
}

/// Writes a standard 44-byte mono 16-bit PCM RIFF/WAVE header into `out` (useful for generating
/// test audio or chimes on-device).
pub fn write_wav_header(out: &mut [u8; 44], sample_rate: u32, num_samples: u32) {
    let data_bytes = num_samples.saturating_mul(2);
    let riff_size = 36u32.saturating_add(data_bytes);
    let byte_rate = sample_rate.saturating_mul(2);

    out[0..4].copy_from_slice(b"RIFF");
    out[4..8].copy_from_slice(&riff_size.to_le_bytes());
    out[8..12].copy_from_slice(b"WAVE");
    out[12..16].copy_from_slice(b"fmt ");
    out[16..20].copy_from_slice(&16u32.to_le_bytes());
    out[20..22].copy_from_slice(&1u16.to_le_bytes()); // PCM
    out[22..24].copy_from_slice(&1u16.to_le_bytes()); // Mono
    out[24..28].copy_from_slice(&sample_rate.to_le_bytes());
    out[28..32].copy_from_slice(&byte_rate.to_le_bytes());
    out[32..34].copy_from_slice(&2u16.to_le_bytes()); // Block align
    out[34..36].copy_from_slice(&16u16.to_le_bytes()); // 16-bit
    out[36..40].copy_from_slice(b"data");
    out[40..44].copy_from_slice(&data_bytes.to_le_bytes());
}

/// Queries current IMS / VoLTE capability (`AT+QCFG="ims"`).
pub async fn volte_status<C: AtatClient>(client: &mut C) -> Result<VolteStatus, VoiceError> {
    Ok(client.send(&QueryImsCmd).await?.0)
}

/// Configures EC21-AU NVRAM for VoLTE (`AT+QCFG="ims",1`, CID 2 `"ims"` `IPV4V6` APN,
/// `AT+QMBNCFG="autosel",1`, and activates `ROW_Generic_3GPP` if needed).
///
/// Returns `Ok(true)` if VoLTE is already active (`+QCFG: "ims",1,1`), or `Ok(false)` if a
/// one-time modem reboot is needed for the NVRAM changes to take effect (after rebooting once,
/// VoLTE remains active automatically on future boots).
pub async fn configure_volte<C: AtatClient>(client: &mut C) -> Result<bool, VoiceError> {
    let st = volte_status(client).await?;
    if st.ims_conf == 1 && st.volte_active {
        info!("EC21-AU VoLTE already active (+QCFG: \"ims\",1,1)");
        return Ok(true);
    }

    client.send(&RawSimpleCmd("AT+QCFG=\"ims\",1")).await?;
    client
        .send(&RawSimpleCmd("AT+CGDCONT=2,\"IPV4V6\",\"ims\""))
        .await?;
    let _ = client.send(&RawSimpleCmd("AT+QMBNCFG=\"autosel\",1")).await;
    let _ = client
        .send(&RawSimpleCmd("AT+QMBNCFG=\"select\",\"ROW_Generic_3GPP\""))
        .await;

    let after = volte_status(client).await?;
    if after.volte_active {
        info!("EC21-AU VoLTE active (+QCFG: \"ims\",1,1)");
        Ok(true)
    } else {
        info!("EC21-AU VoLTE configured in NVRAM (reboot modem once to activate)");
        Ok(false)
    }
}

/// Deletes a file from EC21 `RAM:` or `UFS:` storage (`AT+QFDEL="<path>"`).
pub async fn delete_file<C: AtatClient>(
    client: &mut C,
    modem_path: &str,
) -> Result<(), VoiceError> {
    let mut path = String::<24>::new();
    path.push_str(modem_path)
        .map_err(|_| VoiceError::InvalidPath)?;
    client.send(&DeleteFile { path }).await?;
    Ok(())
}

/// Validates and uploads an in-memory mono 16-bit PCM WAV slice into EC21 `RAM:` or `UFS:`
/// storage via `AT+QFOPEN` + `AT+QFWRITE` + `AT+QFCLOSE`, verifying final file size via
/// `AT+QFLST`.
pub async fn upload_wav_bytes<C: AtatClient>(
    client: &mut C,
    modem_path: &str,
    wav: &[u8],
) -> Result<WavInfo, VoiceError> {
    let info = parse_wav_header(wav)?;
    let mut urc_sub = super::subscribe_urc().ok_or(VoiceError::TooManySubscribers)?;

    let t0 = Instant::now();
    let handle = open_modem_file_for_write(client, modem_path).await?;
    let res: Result<(), VoiceError> = async {
        for chunk in wav.chunks(UPLOAD_CHUNK_BYTES) {
            write_modem_file_chunk(client, &mut urc_sub, handle, chunk).await?;
        }
        Ok(())
    }
    .await;

    let _ = client.send(&CloseFile { handle }).await;
    res?;

    let stored_size = query_file_size(client, modem_path).await?;
    if stored_size != Some(wav.len()) {
        warn!(
            "EC21 file size mismatch for {}: expected {} B, got {:?}",
            modem_path,
            wav.len(),
            stored_size
        );
        return Err(VoiceError::UploadTimeout);
    }

    info!(
        "Uploaded {} ({} B verified, {} Hz, {} ms) in {} ms",
        modem_path,
        wav.len(),
        info.sample_rate,
        info.duration_ms,
        t0.elapsed().as_millis()
    );
    Ok(info)
}

/// Streams a mono 16-bit PCM `.wav` file over HTTPS/HTTP on PPP (`DLCI 2`) directly into EC21
/// storage (`modem_path`, e.g. `"UFS:voice.wav"`) over `DLCI 1` in chunks without buffering the
/// whole file in STM32 SRAM.
#[allow(clippy::too_many_arguments)]
pub async fn fetch_wav_to_modem<C: AtatClient>(
    stack: Stack<'static>,
    bufs: &mut HttpsBuffers,
    tls_seed: u64,
    url: &str,
    headers: &[(&str, &str)],
    verify: TlsVerify<'_>,
    client: &mut C,
    modem_path: &str,
    max_bytes: usize,
) -> Result<WavInfo, VoiceError> {
    let mut urc_sub = super::subscribe_urc().ok_or(VoiceError::TooManySubscribers)?;

    let mut tcp = TcpClient::new(stack, &bufs.tcp_state);
    tcp.set_timeout(Some(DEFAULT_TIMEOUT));
    let dns = DnsSocket::new(stack);
    let tls = TlsConfig::new(tls_seed, &mut bufs.tls_read, &mut bufs.tls_write, verify);
    let mut http = HttpClient::new_with_tls(&tcp, &dns, tls);

    let mut req = http
        .request(Method::GET, url)
        .with_timeout(DEFAULT_TIMEOUT)
        .await
        .map_err(|_| VoiceError::Https(HttpsError::Timeout))?
        .map_err(HttpsError::from)?;
    if !headers.is_empty() {
        req = req.headers(headers);
    }

    let response = req
        .send(&mut bufs.header_rx)
        .with_timeout(DEFAULT_TIMEOUT)
        .await
        .map_err(|_| VoiceError::Https(HttpsError::Timeout))?
        .map_err(HttpsError::from)?;

    let status = response.status.0;
    if !(200..=299).contains(&status) {
        return Err(VoiceError::Https(HttpsError::HttpStatus(status)));
    }

    let mut reader = response.body().reader();

    // Read initial header bytes (up to 128 B in case metadata chunks like `LIST`/`INFO` precede `data`).
    let mut hdr_buf = [0u8; 128];
    let mut hdr_len = 0usize;
    while hdr_len < hdr_buf.len() {
        match reader
            .read(&mut hdr_buf[hdr_len..])
            .with_timeout(DEFAULT_TIMEOUT)
            .await
            .map_err(|_| VoiceError::Https(HttpsError::Timeout))?
        {
            Ok(0) => break,
            Ok(n) => {
                hdr_len += n;
                if hdr_len >= 44 && parse_wav_header(&hdr_buf[..hdr_len]).is_ok() {
                    break;
                }
            }
            Err(e) => return Err(VoiceError::Https(HttpsError::from(e))),
        }
    }

    let wav_info = parse_wav_header(&hdr_buf[..hdr_len])?;
    if hdr_len > max_bytes {
        return Err(VoiceError::FileTooLarge);
    }

    let t0 = Instant::now();
    let handle = open_modem_file_for_write(client, modem_path).await?;
    let mut total_written = 0usize;

    let stream_res: Result<(), VoiceError> = async {
        write_modem_file_chunk(client, &mut urc_sub, handle, &hdr_buf[..hdr_len]).await?;
        total_written += hdr_len;

        let mut chunk = [0u8; UPLOAD_CHUNK_BYTES];
        loop {
            let n = match reader
                .read(&mut chunk)
                .with_timeout(DEFAULT_TIMEOUT)
                .await
                .map_err(|_| VoiceError::Https(HttpsError::Timeout))?
            {
                Ok(0) => break,
                Ok(n) => n,
                Err(_) if total_written >= (wav_info.data_bytes as usize) + 44 => break,
                Err(e) => return Err(VoiceError::Https(HttpsError::from(e))),
            };

            if total_written.saturating_add(n) > max_bytes {
                return Err(VoiceError::FileTooLarge);
            }
            write_modem_file_chunk(client, &mut urc_sub, handle, &chunk[..n]).await?;
            total_written += n;
        }
        Ok(())
    }
    .await;

    let _ = client.send(&CloseFile { handle }).await;
    stream_res?;

    let stored_size = query_file_size(client, modem_path).await?;
    if stored_size != Some(total_written) {
        warn!(
            "EC21 streamed file size mismatch for {}: expected {} B, got {:?}",
            modem_path, total_written, stored_size
        );
        return Err(VoiceError::UploadTimeout);
    }

    info!(
        "Fetched {} -> {} ({} B verified, {} Hz mono 16-bit, {} ms) in {} ms",
        url,
        modem_path,
        total_written,
        wav_info.sample_rate,
        wav_info.duration_ms,
        t0.elapsed().as_millis()
    );
    Ok(wav_info)
}

/// Dials a voice call (`ATD<number>;`) on `DLCI 1`.
pub async fn dial<C: AtatClient>(client: &mut C, number: &str) -> Result<(), VoiceError> {
    if number.len() < 3
        || number.len() > 24
        || !number
            .bytes()
            .all(|b| b.is_ascii_digit() || matches!(b, b'+' | b'*' | b'#'))
    {
        return Err(VoiceError::InvalidNumber);
    }
    client.send(&DialVoiceCmd { number }).await?;
    Ok(())
}

/// Queries the state of an active/ringing mobile-originated voice call (`dir=0, mode=0`) via
/// `AT+CLCC`, ignoring any data-call entries (`mode=1`).
pub async fn query_outgoing_voice_call<C: AtatClient>(
    client: &mut C,
) -> Result<Option<CallState>, VoiceError> {
    Ok(client.send(&QueryClccCmd).await?.0)
}

/// Starts playing a mono 16-bit PCM WAV file from `UFS:` into the **active call uplink** so the
/// remote listener hears it (`AT+QPSND=1,"<filename>",<repeat>,1,0`).
///
/// Automatically strips any leading `"UFS:"` prefix because `AT+QPSND` expects the bare UFS
/// filename (e.g. `"voice.wav"`).
pub async fn play_sound_uplink<C: AtatClient>(
    client: &mut C,
    modem_path: &str,
    repeat: bool,
) -> Result<(), VoiceError> {
    let path = modem_path.strip_prefix("UFS:").unwrap_or(modem_path);
    if path.is_empty() || path.len() > 32 {
        return Err(VoiceError::InvalidPath);
    }
    client.send(&PlaySoundUplinkCmd { path, repeat }).await?;
    Ok(())
}

/// Stops any active `AT+QPSND` playback (`AT+QPSND=0`).
pub async fn stop_sound<C: AtatClient>(client: &mut C) -> Result<(), VoiceError> {
    client.send(&StopPlaySound { control: 0 }).await?;
    Ok(())
}

/// Hangs up any active or ringing voice call cleanly (`AT+CHUP`).
pub async fn hangup<C: AtatClient>(client: &mut C) -> Result<(), VoiceError> {
    client.send(&HangupCall).await?;
    Ok(())
}

/// Places a VoLTE voice call to `number`, waits for the remote party to pick up, plays
/// `modem_path` (e.g. `"UFS:voice.wav"`) into the call uplink, waits for playback to complete
/// (or remote hangup), and hangs up cleanly.
pub async fn call_and_play_wav<C: AtatClient>(
    client: &mut C,
    number: &str,
    modem_path: &str,
    wav: &WavInfo,
    ring_timeout: Duration,
) -> Result<CallOutcome, VoiceError> {
    if let Ok(st) = volte_status(client).await {
        if !st.volte_active {
            warn!("VoLTE reports inactive ({:?}); attempting call anyway", st);
        }
    }

    let mut urc_sub = super::subscribe_urc().ok_or(VoiceError::TooManySubscribers)?;

    info!("Dialing VoLTE call to {}...", number);
    dial(client, number).await?;

    // Wait for remote party to pick up (`CallState::Active`).
    let ring_deadline = Instant::now() + ring_timeout;
    let mut saw_call = false;
    let mut last_state: Option<CallState> = None;

    let answered = loop {
        if Instant::now() >= ring_deadline {
            warn!("Call to {} timed out before pickup", number);
            let _ = hangup(client).await;
            return Ok(CallOutcome::NotAnswered);
        }

        match query_outgoing_voice_call(client).await {
            Ok(Some(state)) => {
                saw_call = true;
                if last_state != Some(state) {
                    info!("Call state -> {:?}", state);
                    last_state = Some(state);
                }
                if state == CallState::Active {
                    break true;
                }
            }
            Ok(None) => {
                if saw_call {
                    info!("Call ended before pickup (rejected/busy)");
                    return Ok(CallOutcome::NotAnswered);
                }
            }
            Err(e) => warn!("CLCC poll error: {:?}", e),
        }

        Timer::after_millis(250).await;
    };

    if !answered {
        return Ok(CallOutcome::NotAnswered);
    }

    // Brief settle so VoLTE RTP media path is open and callee has phone to ear.
    Timer::after(POST_PICKUP_DELAY).await;

    // Drain any stale URCs before starting playback.
    while urc_sub.try_next_message_pure().is_some() {}

    info!(
        "Call answered! Playing {} ({} ms) into uplink...",
        modem_path, wav.duration_ms
    );
    if let Err(e) = play_sound_uplink(client, modem_path, false).await {
        let _ = hangup(client).await;
        return Err(e);
    }

    let play_deadline = Instant::now() + Duration::from_millis((wav.duration_ms as u64) + 5_000);
    let outcome = loop {
        let now = Instant::now();
        if now >= play_deadline {
            info!("Playback deadline reached; hanging up");
            break CallOutcome::Played;
        }

        let wait_urc = async {
            loop {
                if let Urc::PlaySound(res) = urc_sub.next_message_pure().await {
                    return res.status;
                }
            }
        };

        match select(wait_urc, Timer::after_millis(300)).await {
            Either::First(status) => {
                info!("+QPSND finished (status={})", status);
                break CallOutcome::Played;
            }
            Either::Second(()) => {
                if let Ok(None) = query_outgoing_voice_call(client).await {
                    info!("Remote party hung up during playback");
                    break CallOutcome::RemoteHangupDuringPlayback;
                }
            }
        }
    };

    let _ = stop_sound(client).await;
    if outcome == CallOutcome::Played {
        Timer::after(POST_PLAY_DELAY).await;
    }
    let _ = hangup(client).await;
    Ok(outcome)
}

async fn open_modem_file_for_write<C: AtatClient>(
    client: &mut C,
    modem_path: &str,
) -> Result<u32, VoiceError> {
    if modem_path.is_empty() || modem_path.len() > 32 {
        return Err(VoiceError::InvalidPath);
    }
    // Remove any previous file of the same name (ignore error if it does not exist).
    let _ = delete_file(client, modem_path).await;

    let mut path = String::<32>::new();
    path.push_str(modem_path)
        .map_err(|_| VoiceError::InvalidPath)?;
    let resp = client.send(&OpenFile { path, mode: 1 }).await?;
    info!("Opened EC21 file {} (handle={})", modem_path, resp.handle);
    Ok(resp.handle)
}

/// Queries the stored byte size of `modem_path` via `AT+QFLST="<path>"`.
pub async fn query_file_size<C: AtatClient>(
    client: &mut C,
    modem_path: &str,
) -> Result<Option<usize>, VoiceError> {
    if modem_path.is_empty() || modem_path.len() > 32 {
        return Err(VoiceError::InvalidPath);
    }
    Ok(client.send(&QueryFileSizeCmd { path: modem_path }).await?.0)
}

async fn write_modem_file_chunk<C: AtatClient>(
    client: &mut C,
    urc_sub: &mut atat::UrcSubscription<
        'static,
        Urc,
        { super::URC_CAPACITY },
        { super::URC_SUBSCRIBERS },
    >,
    handle: u32,
    chunk: &[u8],
) -> Result<(), VoiceError> {
    if chunk.is_empty() || chunk.len() > UPLOAD_CHUNK_BYTES {
        return Err(VoiceError::InvalidPath);
    }

    while urc_sub.try_next_message_pure().is_some() {}

    let mut cmd = String::<40>::new();
    let _ = write!(cmd, "AT+QFWRITE={},{}\r", handle, chunk.len());
    cmux::write_at_raw(cmd.as_bytes()).await?;

    let wait_connect = async {
        loop {
            if matches!(urc_sub.next_message_pure().await, Urc::Connect) {
                return;
            }
        }
    };
    wait_connect
        .with_timeout(Duration::from_secs(3))
        .await
        .map_err(|_| VoiceError::UploadTimeout)?;

    let resp = client
        .send_with(&QfWriteFinishCmd, async |writer| {
            for (i, sub) in chunk.chunks(SUBFRAME_BYTES).enumerate() {
                if i > 0 {
                    Timer::after(SUBFRAME_PACING).await;
                }
                writer.write_all(sub).await?;
            }
            Ok(())
        })
        .await?;
    if let Some(written) = resp.written {
        if written != chunk.len() {
            warn!(
                "AT+QFWRITE short write: wrote {} of {} bytes",
                written,
                chunk.len()
            );
            return Err(VoiceError::UploadTimeout);
        }
    }
    Ok(())
}

struct FileSizeResp(Option<usize>);
impl atat::AtatResp for FileSizeResp {}

struct QueryFileSizeCmd<'a> {
    path: &'a str,
}

impl<'a> AtatCmd for QueryFileSizeCmd<'a> {
    type Response = FileSizeResp;
    const MAX_TIMEOUT_MS: u32 = 2000;
    const EXPECTS_RESPONSE_CODE: bool = true;

    fn write(&self, buf: &mut [u8]) -> usize {
        let mut cmd = String::<48>::new();
        let _ = write!(cmd, "AT+QFLST=\"{}\"\r", self.path);
        let bytes = cmd.as_bytes();
        let n = bytes.len().min(buf.len());
        buf[..n].copy_from_slice(&bytes[..n]);
        n
    }

    fn parse(
        &self,
        resp: Result<&[u8], atat::InternalError>,
    ) -> Result<Self::Response, atat::Error> {
        let raw = resp?;
        let text = core::str::from_utf8(raw).map_err(|_| atat::Error::Parse)?;
        // Format: +QFLST: "RAM:voice.wav",32044
        let size = text.split("+QFLST:").nth(1).and_then(|after| {
            after
                .split(',')
                .nth(1)
                .and_then(|s| s.trim().split_whitespace().next())
                .and_then(|s| s.parse::<usize>().ok())
        });
        Ok(FileSizeResp(size))
    }
}

struct RawSimpleCmd<'a>(&'a str);
impl<'a> AtatCmd for RawSimpleCmd<'a> {
    type Response = NoResponse;
    const MAX_TIMEOUT_MS: u32 = 3000;
    const EXPECTS_RESPONSE_CODE: bool = true;

    fn write(&self, buf: &mut [u8]) -> usize {
        let b = self.0.as_bytes();
        let n = b.len().min(buf.len().saturating_sub(1));
        buf[..n].copy_from_slice(&b[..n]);
        buf[n] = b'\r';
        n + 1
    }

    fn parse(
        &self,
        resp: Result<&[u8], atat::InternalError>,
    ) -> Result<Self::Response, atat::Error> {
        resp?;
        Ok(NoResponse)
    }
}

struct VolteStatusResp(VolteStatus);
impl atat::AtatResp for VolteStatusResp {}

struct QueryImsCmd;
impl AtatCmd for QueryImsCmd {
    type Response = VolteStatusResp;
    const MAX_TIMEOUT_MS: u32 = 1000;
    const EXPECTS_RESPONSE_CODE: bool = true;

    fn write(&self, buf: &mut [u8]) -> usize {
        let cmd = b"AT+QCFG=\"ims\"\r";
        buf[..cmd.len()].copy_from_slice(cmd);
        cmd.len()
    }

    fn parse(
        &self,
        resp: Result<&[u8], atat::InternalError>,
    ) -> Result<Self::Response, atat::Error> {
        let raw = resp?;
        let text = core::str::from_utf8(raw).map_err(|_| atat::Error::Parse)?;
        // Format: +QCFG: "ims",<conf>,<volte_cap>
        let after = text
            .split("\"ims\",")
            .nth(1)
            .ok_or(atat::Error::Parse)?
            .trim();
        let mut parts = after.split(',');
        let ims_conf = parts
            .next()
            .and_then(|s| s.trim().parse::<u8>().ok())
            .ok_or(atat::Error::Parse)?;
        let cap = parts
            .next()
            .and_then(|s| s.trim().split_whitespace().next())
            .and_then(|s| s.parse::<u8>().ok())
            .unwrap_or(0);
        Ok(VolteStatusResp(VolteStatus {
            ims_conf,
            volte_active: cap != 0,
        }))
    }
}

struct QfWriteResp {
    written: Option<usize>,
}
impl atat::AtatResp for QfWriteResp {}

struct QfWriteFinishCmd;

impl AtatCmd for QfWriteFinishCmd {
    type Response = QfWriteResp;
    const MAX_TIMEOUT_MS: u32 = 7000;
    const EXPECTS_RESPONSE_CODE: bool = true;

    fn write(&self, _buf: &mut [u8]) -> usize {
        0
    }

    fn parse(
        &self,
        resp: Result<&[u8], atat::InternalError>,
    ) -> Result<Self::Response, atat::Error> {
        let raw = resp?;
        let written = core::str::from_utf8(raw).ok().and_then(|text| {
            text.split("+QFWRITE:")
                .nth(1)
                .and_then(|after| after.trim().split(',').next())
                .and_then(|s| s.trim().parse::<usize>().ok())
        });
        Ok(QfWriteResp { written })
    }
}

struct DialVoiceCmd<'a> {
    number: &'a str,
}

impl<'a> AtatCmd for DialVoiceCmd<'a> {
    type Response = NoResponse;
    const MAX_TIMEOUT_MS: u32 = 10_000;
    const EXPECTS_RESPONSE_CODE: bool = true;

    fn write(&self, buf: &mut [u8]) -> usize {
        let mut cmd = String::<32>::new();
        let _ = write!(cmd, "ATD{};\r", self.number);
        let bytes = cmd.as_bytes();
        let n = bytes.len().min(buf.len());
        buf[..n].copy_from_slice(&bytes[..n]);
        n
    }

    fn parse(
        &self,
        resp: Result<&[u8], atat::InternalError>,
    ) -> Result<Self::Response, atat::Error> {
        resp?;
        Ok(NoResponse)
    }
}

struct PlaySoundUplinkCmd<'a> {
    path: &'a str,
    repeat: bool,
}

impl<'a> AtatCmd for PlaySoundUplinkCmd<'a> {
    type Response = NoResponse;
    const MAX_TIMEOUT_MS: u32 = 3000;
    const EXPECTS_RESPONSE_CODE: bool = true;

    fn write(&self, buf: &mut [u8]) -> usize {
        let mut cmd = String::<64>::new();
        let _ = write!(
            cmd,
            "AT+QPSND=1,\"{}\",{},1,0\r",
            self.path,
            u8::from(self.repeat)
        );
        let bytes = cmd.as_bytes();
        let n = bytes.len().min(buf.len());
        buf[..n].copy_from_slice(&bytes[..n]);
        n
    }

    fn parse(
        &self,
        resp: Result<&[u8], atat::InternalError>,
    ) -> Result<Self::Response, atat::Error> {
        resp?;
        Ok(NoResponse)
    }
}

struct ClccResp(Option<CallState>);
impl atat::AtatResp for ClccResp {}

struct QueryClccCmd;
impl AtatCmd for QueryClccCmd {
    type Response = ClccResp;
    const MAX_TIMEOUT_MS: u32 = 1000;
    const EXPECTS_RESPONSE_CODE: bool = true;

    fn write(&self, buf: &mut [u8]) -> usize {
        let cmd = b"AT+CLCC\r";
        buf[..cmd.len()].copy_from_slice(cmd);
        cmd.len()
    }

    fn parse(
        &self,
        resp: Result<&[u8], atat::InternalError>,
    ) -> Result<Self::Response, atat::Error> {
        let raw = resp?;
        let text = core::str::from_utf8(raw).map_err(|_| atat::Error::Parse)?;
        for line in text.lines() {
            let line = line.trim();
            let Some(rest) = line.strip_prefix("+CLCC:") else {
                continue;
            };
            // +CLCC: <idx>,<dir>,<stat>,<mode>,<mpty>[,<number>,<type>]
            let mut parts = rest.trim().split(',');
            let _idx = parts.next();
            let dir = parts.next().and_then(|s| s.trim().parse::<u8>().ok());
            let stat = parts.next().and_then(|s| s.trim().parse::<u8>().ok());
            let mode = parts.next().and_then(|s| s.trim().parse::<u8>().ok());
            if dir == Some(0) && mode == Some(0) {
                if let Some(st) = stat {
                    return Ok(ClccResp(Some(CallState::from_raw(st))));
                }
            }
        }
        Ok(ClccResp(None))
    }
}
