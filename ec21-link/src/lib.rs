//! The link between the Quectel EC21 (Linux, `ec21-boardd`) and the STM32
//! supervisor firmware: message types and framing. `no_std`, shared by both
//! ends.
//!
//! # Transport
//!
//! The EC21's main UART (STM32 `USART6`) belongs to the modem firmware's AT
//! port. Linux leaves the controller alone (its DT node is disabled: Linux's
//! serial driver on the same controller wedges the modem's port until the
//! modem restarts), so everything goes through the modem's AT command
//! forwarding:
//!
//! * **STM32 -> EC21**: `AT+QFOTADL="<frame>"\r` ([`up_command`]). The modem
//!   forwards the command to `ec21-boardd` over QMI and finishes it with `OK`
//!   once the daemon has accepted the frame (`ERROR` if it was rejected or no
//!   daemon is registered; retry later). With nothing to say the STM32 sends
//!   [`Up::Poll`].
//! * **EC21 -> STM32**: the daemon's answer to each forwarded command may
//!   carry one downward frame, which the modem prints before `OK` as
//!   `+QFOTADL: <frame>` ([`down_response`], [`parse_down_response`]). The
//!   STM32 polls again at once after receiving one.
//!
//! A frame is base64 of the postcard encoding of the message followed by a
//! CRC-16/CCITT-FALSE (little endian).
//!
//! # Reliability
//!
//! Requests ([`Down::Request`]) carry a sequence number and are answered by a
//! [`Up::Reply`] with the same number; the daemon retries unanswered requests
//! and the STM32 answers a repeated sequence number from its last reply
//! without running the command again. Upward frames are acknowledged by the
//! AT `OK`.

#![no_std]

use heapless::Vec;
use serde::{Deserialize, Serialize};

/// Bumped on incompatible changes; exchanged in the hellos.
pub const VERSION: u8 = 5;
/// Forwardable AT command the modem relays to Linux (one of the firmware's
/// built-in names; custom names are rejected).
pub const AT_COMMAND: &str = "+QFOTADL";
/// Prefix of the response line carrying a downward frame (the modem prints
/// only response text that starts with the command name).
pub const DOWN_PREFIX: &str = "+QFOTADL: ";
/// Longest base64 frame the modem forwards intact (tested to 500).
pub const MAX_FRAME_CHARS: usize = 480;
/// Longest encoded message plus CRC.
pub const MAX_PAYLOAD: usize = MAX_FRAME_CHARS / 4 * 3;
/// NFC transfers per request.
pub const NFC_CHUNK: usize = 256;
/// Notes per [`Command::Melody`] request.
pub const MAX_NOTES: usize = 32;
/// Notes (or mixed steps) the STM32 holds for one tune (sent in chunks of
/// [`MAX_NOTES`] or [`MAX_STEPS`]).
pub const MAX_TUNE_NOTES: usize = 8192;
/// Most steps per [`Command::Mix`] request. A full request of large steps
/// does not fit in a frame: senders add steps while [`encode`] succeeds.
pub const MAX_STEPS: usize = 48;
/// Voices sounding at once in a mixed tune.
pub const MAX_VOICES: usize = 4;
/// Threshold levels per motion check.
pub const MAX_LEVELS: usize = 4;

/// EC21 -> STM32.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Down {
    /// The daemon (re)started and is listening; the STM32 answers with
    /// [`Up::Hello`].
    Hello { version: u8 },
    Request { seq: u16, command: Command },
    /// The daemon is stopping: hold upward messages and only poll slowly
    /// until a daemon answers with a hello. Keeps frames from being forwarded
    /// to a daemon that will not answer them (which blocks the AT port until
    /// another client answers).
    Pause,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Command {
    Ping,
    Status,
    Led(LedMode),
    Beep { freq_hz: u16, ms: u16 },
    /// Play notes in order (`freq_hz` 0 is a rest), replacing whatever is
    /// playing. With `append` the notes extend the tune being played instead
    /// (a long tune is sent in chunks; `repeat` of the first chunk applies).
    /// The whole tune plays `repeat` extra times, then [`Event::SoundDone`].
    Melody { notes: Vec<Note, MAX_NOTES>, repeat: u8, append: bool },
    BuzzerStop,
    /// Buzzer loudness, 0-100.
    Volume { percent: u8 },
    NfcInfo,
    NfcRead { addr: u16, len: u16 },
    NfcWrite { addr: u16, data: Vec<u8, NFC_CHUNK> },
    ImuRead,
    /// Arm one motion check (`None` disarms it). Arming the move check
    /// takes the current orientation and gyro offset as the at-rest
    /// reference, so the board should be still.
    ImuGuard { check: Check, config: Option<CheckConfig> },
    /// Power-cycle the EC21 if no request arrives for this long (0 disables).
    Watchdog { timeout_s: u16 },
    /// Cut the EC21's power after the delay (by then Linux has shut down
    /// and the EC21 has powered itself off). With `wake_on_nfc` a phone
    /// writing the NFC tag powers it back on.
    PowerOff { delay_ms: u32, wake_on_nfc: bool },
    /// Cut power after the delay, then cold-boot the EC21.
    PowerCycle { delay_ms: u32 },
    /// Like [`Command::Melody`], but each step sounds up to [`MAX_VOICES`]
    /// tones at once: the buzzer runs as an ultrasonic PWM carrier whose
    /// duty follows the sum of the voices.
    Mix { steps: Vec<Step, MAX_STEPS>, wave: Wave, repeat: u8, append: bool },
}

/// One step of a mixed tune: the voices' frequencies (0 is a silent voice;
/// a voice keeps its position, so its phase runs on across steps) and how
/// long they sound.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Step {
    pub freqs: Vec<u16, MAX_VOICES>,
    pub ms: u16,
}

/// Waveform of a mixed tune's voices.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Wave {
    Square,
    Triangle,
    Sine,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum LedMode {
    Off,
    On,
    Blink { on_ms: u16, off_ms: u16 },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Note {
    pub freq_hz: u16,
    pub ms: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Check {
    /// Acceleration away from the at-rest reading (so tilting counts as
    /// well as shoving), and rotation rate: [`Event::Moved`].
    Move,
    /// Acceleration magnitude away from 1 g (an impact, or a drop: free fall
    /// reads 1000), and rotation rate: [`Event::Shock`].
    Shock,
}

/// One threshold level; a level is reached when either value is exceeded
/// (0 turns that half off).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Level {
    pub accel_mg: u16,
    pub gyro_dps: u16,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct CheckConfig {
    /// Levels, normally ascending; an event reports the highest one reached.
    pub levels: Vec<Level, MAX_LEVELS>,
    /// How long a level must stay reached before the check trips (0: one
    /// sample; samples are 10 ms apart).
    pub debounce_ms: u16,
    /// Peaks are collected this long after tripping, then reported.
    pub window_ms: u16,
    /// Least time between events, unless a higher level is reached.
    pub holdoff_ms: u16,
}

/// STM32 -> EC21.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Up {
    /// Must stay the first variant with `version` first: [`hello_version`]
    /// reads it from a frame of any link version.
    Hello { version: u8, status: Status },
    Reply { seq: u16, reply: Reply },
    Event(Event),
    /// Nothing to send; asks for a downward frame.
    Poll,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Reply {
    Ok,
    Error(ErrorCode),
    Pong,
    Status(Status),
    NfcInfo { uid: [u8; 8], mem_bytes: u16 },
    NfcData(Vec<u8, NFC_CHUNK>),
    Imu(ImuSample),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum ErrorCode {
    BadRequest,
    Busy,
    /// The peripheral did not respond.
    Device,
    Unsupported,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Status {
    /// STM32 uptime.
    pub uptime_s: u32,
    pub watchdog_s: u16,
    /// The STM32 power-cycled the EC21 because the watchdog expired, since
    /// the last hello.
    pub watchdog_fired: bool,
    /// Why the EC21 last powered on.
    pub power_on: PowerOn,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum PowerOn {
    /// The STM32 started (reset, flashed, battery connected).
    Start,
    /// A `PowerCycle` request.
    Command,
    /// The watchdog expired.
    Watchdog,
    /// A phone wrote the NFC tag while the EC21 was off.
    Nfc,
    /// Bench control over SWD.
    Bench,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct ImuSample {
    pub accel_mg: [i16; 3],
    /// Degrees per second x 10.
    pub gyro_ddps: [i16; 3],
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Event {
    /// The move check tripped (see [`Check::Move`]).
    Moved(MotionPeak),
    /// The shock check tripped (see [`Check::Shock`]).
    Shock(MotionPeak),
    /// A phone wrote the NFC tag.
    NfcRfWrite,
    /// A tune or beep finished (not stopped or replaced).
    SoundDone,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct MotionPeak {
    /// Highest level reached (index into the check's levels).
    pub level: u8,
    /// Peaks over the check's window.
    pub accel_mg: u16,
    pub gyro_dps: u16,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub enum Error {
    /// Output buffer too small or message too large.
    TooLong,
    Base64,
    Crc,
    Decode,
}

/// CRC-16/CCITT-FALSE.
pub fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xffff;
    for &b in data {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 { (crc << 1) ^ 0x1021 } else { crc << 1 };
        }
    }
    crc
}

const B64: &[u8; 64] = b"ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";

fn b64_encode(input: &[u8], out: &mut [u8]) -> Result<usize, Error> {
    let len = input.len().div_ceil(3) * 4;
    if out.len() < len {
        return Err(Error::TooLong);
    }
    for (i, chunk) in input.chunks(3).enumerate() {
        let b = [chunk[0], *chunk.get(1).unwrap_or(&0), *chunk.get(2).unwrap_or(&0)];
        let o = &mut out[i * 4..i * 4 + 4];
        o[0] = B64[usize::from(b[0] >> 2)];
        o[1] = B64[usize::from((b[0] & 3) << 4 | b[1] >> 4)];
        o[2] = if chunk.len() > 1 { B64[usize::from((b[1] & 15) << 2 | b[2] >> 6)] } else { b'=' };
        o[3] = if chunk.len() > 2 { B64[usize::from(b[2] & 63)] } else { b'=' };
    }
    Ok(len)
}

fn b64_value(c: u8) -> Option<u8> {
    match c {
        b'A'..=b'Z' => Some(c - b'A'),
        b'a'..=b'z' => Some(c - b'a' + 26),
        b'0'..=b'9' => Some(c - b'0' + 52),
        b'+' => Some(62),
        b'/' => Some(63),
        _ => None,
    }
}

fn b64_decode(input: &[u8], out: &mut [u8]) -> Result<usize, Error> {
    let input = input.strip_suffix(b"==").or_else(|| input.strip_suffix(b"=")).unwrap_or(input);
    let mut acc: u32 = 0;
    let mut bits = 0;
    let mut n = 0;
    for &c in input {
        acc = acc << 6 | u32::from(b64_value(c).ok_or(Error::Base64)?);
        bits += 6;
        if bits >= 8 {
            bits -= 8;
            *out.get_mut(n).ok_or(Error::TooLong)? = (acc >> bits) as u8;
            n += 1;
        }
    }
    Ok(n)
}

/// Encodes `msg` as a frame (base64 text) into `out`; returns its length.
pub fn encode<T: Serialize>(msg: &T, out: &mut [u8]) -> Result<usize, Error> {
    let mut raw = [0u8; MAX_PAYLOAD];
    let used = postcard::to_slice(msg, &mut raw[..MAX_PAYLOAD - 2]).map_err(|_| Error::TooLong)?.len();
    let crc = crc16(&raw[..used]);
    raw[used..used + 2].copy_from_slice(&crc.to_le_bytes());
    let n = b64_encode(&raw[..used + 2], out)?;
    if n > MAX_FRAME_CHARS {
        return Err(Error::TooLong);
    }
    Ok(n)
}

/// Decodes a frame (base64 text, surrounding whitespace allowed).
pub fn decode<T: for<'de> Deserialize<'de>>(frame: &[u8]) -> Result<T, Error> {
    let frame = trim(frame);
    let mut raw = [0u8; MAX_PAYLOAD + 3];
    let n = b64_decode(frame, &mut raw)?;
    if n < 3 {
        return Err(Error::Decode);
    }
    let (body, crc) = raw[..n].split_at(n - 2);
    if crc16(body).to_le_bytes() != crc {
        return Err(Error::Crc);
    }
    postcard::from_bytes(body).map_err(|_| Error::Decode)
}

fn trim(mut s: &[u8]) -> &[u8] {
    while let [first, rest @ ..] = s
        && first.is_ascii_whitespace()
    {
        s = rest;
    }
    while let [rest @ .., last] = s
        && last.is_ascii_whitespace()
    {
        s = rest;
    }
    s
}

/// Builds the AT command that carries `msg` upward: `AT+QFOTADL="<frame>"\r`.
pub fn up_command(msg: &Up, out: &mut [u8]) -> Result<usize, Error> {
    let head = b"AT+QFOTADL=\"";
    let tail = b"\"\r";
    if out.len() < head.len() + tail.len() {
        return Err(Error::TooLong);
    }
    out[..head.len()].copy_from_slice(head);
    let room = out.len() - tail.len();
    let n = encode(msg, &mut out[head.len()..room])?;
    let end = head.len() + n;
    out[end..end + tail.len()].copy_from_slice(tail);
    Ok(end + tail.len())
}

/// Builds the response text that carries `msg` downward:
/// `+QFOTADL: <frame>`.
pub fn down_response(msg: &Down, out: &mut [u8]) -> Result<usize, Error> {
    let p = DOWN_PREFIX.as_bytes();
    if out.len() < p.len() {
        return Err(Error::TooLong);
    }
    out[..p.len()].copy_from_slice(p);
    let n = encode(msg, &mut out[p.len()..])?;
    Ok(p.len() + n)
}

/// Parses a received line: `Some` for a valid downward frame, `None` for any
/// other text (AT responses, URCs) or a corrupt frame.
pub fn parse_down_response(line: &[u8]) -> Option<Down> {
    let line = trim(line);
    let frame = line.strip_prefix(DOWN_PREFIX.as_bytes())?;
    decode(frame).ok()
}

/// Whether `line` looks like a downward frame (for error reporting).
pub fn is_down_response(line: &[u8]) -> bool {
    trim(line).starts_with(DOWN_PREFIX.as_bytes())
}

/// Extracts the frame from a forwarded `+QFOTADL` argument (with or without
/// its quotes and trailing NUL) and decodes it.
pub fn parse_up_argument(arg: &[u8]) -> Result<Up, Error> {
    let mut a = trim(arg);
    a = a.strip_suffix(&[0]).unwrap_or(a);
    a = a.strip_prefix(b"\"").unwrap_or(a);
    a = a.strip_suffix(b"\"").unwrap_or(a);
    decode(a)
}

/// The link version of an upward hello in a forwarded argument, even one
/// this version cannot decode (to report a firmware/daemon mismatch).
pub fn hello_version(arg: &[u8]) -> Option<u8> {
    let mut a = trim(arg);
    a = a.strip_suffix(&[0]).unwrap_or(a);
    a = a.strip_prefix(b"\"").unwrap_or(a);
    a = a.strip_suffix(b"\"").unwrap_or(a);
    let mut raw = [0u8; MAX_PAYLOAD + 3];
    let n = b64_decode(trim(a), &mut raw).ok()?;
    let (body, crc) = raw[..n].split_at(n.checked_sub(2)?);
    if crc16(body).to_le_bytes() != crc {
        return None;
    }
    // Variant 0 (Hello), then the version byte.
    match body {
        [0, version, ..] => Some(*version),
        _ => None,
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    #[test]
    fn hello_version_of_any_frame() {
        let status = Status { uptime_s: 1, watchdog_s: 0, watchdog_fired: false, power_on: PowerOn::Start };
        let mut cmd = [0u8; 600];
        let n = up_command(&Up::Hello { version: VERSION, status }, &mut cmd).unwrap();
        let arg = &cmd[b"AT+QFOTADL=".len()..n - 1];
        assert_eq!(hello_version(arg), Some(VERSION));
        let n = up_command(&Up::Poll, &mut cmd).unwrap();
        assert_eq!(hello_version(&cmd[b"AT+QFOTADL=".len()..n - 1]), None);
    }

    #[test]
    fn crc_check_value() {
        assert_eq!(crc16(b"123456789"), 0x29b1);
    }

    #[test]
    fn base64_round_trip() {
        for len in 0..40usize {
            let data: std::vec::Vec<u8> = (0..len as u8).map(|i| i.wrapping_mul(37)).collect();
            let mut enc = [0u8; 64];
            let n = b64_encode(&data, &mut enc).unwrap();
            let mut dec = [0u8; 64];
            let m = b64_decode(&enc[..n], &mut dec).unwrap();
            assert_eq!(&dec[..m], &data[..]);
        }
        let mut enc = [0u8; 8];
        let n = b64_encode(b"Man", &mut enc).unwrap();
        assert_eq!(&enc[..n], b"TWFu");
    }

    #[test]
    fn down_round_trip() {
        let mut notes = Vec::new();
        notes.push(Note { freq_hz: 440, ms: 200 }).unwrap();
        let msg = Down::Request { seq: 7, command: Command::Melody { notes, repeat: 1, append: false } };
        let mut line = [0u8; 600];
        let n = down_response(&msg, &mut line).unwrap();
        assert!(line[..n].starts_with(b"+QFOTADL: "));
        assert_eq!(parse_down_response(&line[..n]), Some(msg));
        assert_eq!(parse_down_response(b"OK"), None);
        assert_eq!(parse_down_response(b"+QIND: SMS DONE"), None);
    }

    #[test]
    fn full_mix_request_of_two_voice_steps_fits() {
        // Two voices around 1 kHz, sixteenth notes: what packs a request.
        let step = Step { freqs: Vec::from_slice(&[16383, 16383]).unwrap(), ms: 127 };
        let mut steps = Vec::new();
        while steps.push(step.clone()).is_ok() {}
        let msg = Down::Request { seq: 65535, command: Command::Mix { steps, wave: Wave::Sine, repeat: 255, append: true } };
        let mut line = [0u8; 600];
        let n = down_response(&msg, &mut line).unwrap();
        assert!(n - b"+QFOTADL: ".len() <= MAX_FRAME_CHARS);
        assert_eq!(parse_down_response(&line[..n]), Some(msg));
    }

    #[test]
    fn up_round_trip_largest() {
        let data = Vec::from_slice(&[0xa5; NFC_CHUNK]).unwrap();
        let msg = Up::Reply { seq: 65535, reply: Reply::NfcData(data) };
        let mut cmd = [0u8; 600];
        let n = up_command(&msg, &mut cmd).unwrap();
        assert!(cmd[..n].starts_with(b"AT+QFOTADL=\"") && cmd[..n].ends_with(b"\"\r"));
        let frame = &cmd[b"AT+QFOTADL=".len()..n - 1];
        assert!(frame.len() - 2 <= MAX_FRAME_CHARS);
        // As the modem forwards it: quoted, NUL-terminated.
        let mut arg = std::vec::Vec::from(frame);
        arg.push(0);
        assert_eq!(parse_up_argument(&arg), Ok(msg));
    }

    #[test]
    fn corruption_detected() {
        let msg = Up::Event(Event::Moved(MotionPeak { level: 1, accel_mg: 300, gyro_dps: 45 }));
        let mut f = [0u8; 64];
        let n = encode(&msg, &mut f).unwrap();
        f[1] = if f[1] == b'A' { b'B' } else { b'A' };
        assert!(matches!(decode::<Up>(&f[..n]), Err(Error::Crc | Error::Decode)));
    }
}
