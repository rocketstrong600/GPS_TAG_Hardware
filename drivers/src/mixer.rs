//! Additive synthesis for the buzzer's mixed mode: up to [`VOICES`] tones
//! summed into PWM duty values. The PWM timer runs at a fixed ultrasonic
//! carrier and each period takes the next sample (DMA on the update event),
//! so the transducer follows the average of the duty: the summed waveform.
//!
//! No hardware here (no dependencies), so it can be tested on the host.

/// Voices sounding at once.
pub const VOICES: usize = 4;

/// Waveform of every voice.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Wave {
    Square,
    Triangle,
    Sine,
}

/// One period of a sine, 256 steps, ±32767 (Bhaskara I's approximation,
/// within 0.2%; integer-only so it can be built at compile time).
static SINE: [i16; 256] = sine_table();

const fn sine_table() -> [i16; 256] {
    let mut t = [0i16; 256];
    let n: i64 = 128;
    let mut i = 0;
    while i < 128 {
        let x = i as i64;
        let p = x * (n - x);
        let v = 32767 * 16 * p / (5 * n * n - 4 * p);
        t[i] = v as i16;
        t[i + 128] = -(v as i16);
        i += 1;
    }
    t
}

/// The voices and their phases; fills sample buffers with duty values in
/// `0..=top`, centred on `top / 2`.
pub struct Mixer {
    sample_hz: u32,
    top: i32,
    wave: Wave,
    phase: [u32; VOICES],
    inc: [u32; VOICES],
    /// `2^47 / inc`: turns a phase within one step of an edge into the
    /// distance to it in Q15 with one multiply (band-limited square).
    recip: [u32; VOICES],
    /// Per-voice amplitude: `(acc * scale) >> 15` is the offset from centre.
    scale: i32,
}

impl Mixer {
    pub fn new(sample_hz: u32, top: u32, wave: Wave) -> Self {
        Self { sample_hz, top: top as i32, wave, phase: [0; VOICES], inc: [0; VOICES], recip: [0; VOICES], scale: 0 }
    }

    /// Sets the voices' frequencies, one entry per voice of the tune (0:
    /// silent). Every voice of the tune gets the same share of the full
    /// swing, whether or not the others are sounding, so the balance holds
    /// (one voice resting does not make the others louder); `volume`
    /// (0-100) scales it.
    pub fn set_voices(&mut self, freqs: &[u16], volume: u8) {
        for v in 0..VOICES {
            let f = freqs.get(v).copied().unwrap_or(0);
            // Above Nyquist a voice would alias; leave it silent.
            let f = if u32::from(f) * 2 >= self.sample_hz { 0 } else { f };
            self.inc[v] = ((u64::from(f) << 32) / u64::from(self.sample_hz)) as u32;
            self.recip[v] = if self.inc[v] == 0 { 0 } else { ((1u64 << 47) / u64::from(self.inc[v])).min(u64::from(u32::MAX)) as u32 };
        }
        let voices = freqs.len().clamp(1, VOICES) as i32;
        self.scale = self.top / 2 * i32::from(volume.min(100)) / 100 / voices;
    }

    /// Fills `out` with the next samples.
    pub fn fill(&mut self, out: &mut [u16]) {
        match self.wave {
            Wave::Square => self.fill_square(out),
            Wave::Triangle => self.fill_with(out, |p| {
                let x = (p >> 16) as i32; // 0..65536
                if x < 32768 { 2 * x - 32767 } else { 2 * (65535 - x) - 32767 }
            }),
            Wave::Sine => self.fill_with(out, |p| i32::from(SINE[(p >> 24) as usize])),
        }
    }

    /// Square with PolyBLEP edges: a naive square sampled at 40 kHz puts
    /// its high harmonics back into the audible band as off-pitch tones;
    /// rounding each edge over one sample either side removes most of them.
    fn fill_square(&mut self, out: &mut [u16]) {
        let mid = self.top / 2;
        for s in out {
            let mut acc = 0i32;
            for v in 0..VOICES {
                let inc = self.inc[v];
                if inc != 0 {
                    let p = self.phase[v].wrapping_add(inc);
                    self.phase[v] = p;
                    let naive = if p < 0x8000_0000 { 32767 } else { -32767 };
                    // Rising edge at phase 0, falling at one half.
                    acc += naive + blep(p, inc, self.recip[v]) - blep(p.wrapping_add(0x8000_0000), inc, self.recip[v]);
                }
            }
            *s = (mid + ((acc * self.scale) >> 15)).clamp(0, self.top) as u16;
        }
    }

    #[inline(always)]
    fn fill_with(&mut self, out: &mut [u16], wave: impl Fn(u32) -> i32) {
        let mid = self.top / 2;
        for s in out {
            let mut acc = 0i32;
            for v in 0..VOICES {
                if self.inc[v] != 0 {
                    self.phase[v] = self.phase[v].wrapping_add(self.inc[v]);
                    acc += wave(self.phase[v]);
                }
            }
            *s = (mid + ((acc * self.scale) >> 15)).clamp(0, self.top) as u16;
        }
    }
}

/// PolyBLEP correction (Q15) for a +2 step at phase 0, sampled at phase
/// `p` with phase step `inc` (`recip` = `2^47 / inc`).
#[inline(always)]
fn blep(p: u32, inc: u32, recip: u32) -> i32 {
    if p < inc {
        // Just after the edge: x = p / inc in [0, 1); 2x - x^2 - 1.
        let x = ((u64::from(p) * u64::from(recip)) >> 32) as i32;
        2 * x - ((x * x) >> 15) - 32768
    } else if p > inc.wrapping_neg() {
        // Just before it: u = (2^32 - p) / inc in (0, 1]; u^2 - 2u + 1.
        let u = ((u64::from(p.wrapping_neg()) * u64::from(recip)) >> 32) as i32;
        ((u * u) >> 15) - 2 * u + 32768
    } else {
        0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sine_table_is_a_sine() {
        for (i, &v) in SINE.iter().enumerate() {
            let exact = (i as f64 / 256.0 * core::f64::consts::TAU).sin() * 32767.0;
            assert!((f64::from(v) - exact).abs() < 70.0, "{i}: {v} vs {exact}");
        }
    }

    #[test]
    fn stays_in_range_and_centred() {
        for wave in [Wave::Square, Wave::Triangle, Wave::Sine] {
            let mut m = Mixer::new(40_000, 400, wave);
            m.set_voices(&[440, 554, 659, 880], 100);
            let mut buf = [0u16; 4000];
            m.fill(&mut buf);
            assert!(buf.iter().all(|&s| s <= 400));
            let mean = buf.iter().map(|&s| u32::from(s)).sum::<u32>() / buf.len() as u32;
            assert!((190..=210).contains(&mean), "{wave:?} mean {mean}");
            assert!(*buf.iter().max().unwrap() > 300, "{wave:?} uses the swing");
        }
    }

    #[test]
    fn one_square_voice_swings_fully_at_its_frequency() {
        let mut m = Mixer::new(40_000, 400, Wave::Square);
        m.set_voices(&[1000], 100);
        let mut buf = [0u16; 400]; // 10 ms: 10 periods of 40 samples
        m.fill(&mut buf);
        // Flat tops at full swing; only the samples next to an edge are rounded.
        let flat = buf.iter().filter(|&&s| s <= 1 || s >= 399).count();
        assert!(flat >= 340, "{flat}");
        let rising = buf.windows(2).filter(|w| w[0] < 200 && w[1] >= 200).count();
        assert_eq!(rising, 10);
    }

    /// Magnitude of one frequency (Goertzel), relative to full scale.
    fn tone(buf: &[u16], top: f64, hz: f64, fs: f64) -> f64 {
        let w = 2.0 * core::f64::consts::PI * hz / fs;
        let (mut s1, mut s2) = (0.0, 0.0);
        for (i, &v) in buf.iter().enumerate() {
            let win = 0.5 - 0.5 * (2.0 * core::f64::consts::PI * i as f64 / buf.len() as f64).cos();
            let x = (f64::from(v) / top - 0.5) * win;
            let s0 = x + 2.0 * w.cos() * s1 - s2;
            s2 = s1;
            s1 = s0;
        }
        (s1 * s1 + s2 * s2 - 2.0 * w.cos() * s1 * s2).sqrt() / buf.len() as f64
    }

    #[test]
    fn square_aliases_are_suppressed() {
        // 1047 Hz at 40 kHz: the 41st harmonic folds back to 2927 Hz, the
        // 37th to 1261 Hz, the 43rd to 5021 Hz.
        let (fs, f0, top) = (40_000.0, 1047.0, 400.0);
        let mut m = Mixer::new(40_000, 400, Wave::Square);
        m.set_voices(&[1047], 100);
        let mut buf = vec![0u16; 40_000];
        m.fill(&mut buf);
        let fund = tone(&buf, top, f0, fs);
        let mut naive = vec![0u16; 40_000];
        let mut phase = 0u32;
        let inc = ((1047u64 << 32) / 40_000) as u32;
        for s in &mut naive {
            phase = phase.wrapping_add(inc);
            *s = if phase < 0x8000_0000 { 400 } else { 0 };
        }
        for alias in [2927.0, 1261.0, 5021.0] {
            let db = |b: &[u16]| 20.0 * (tone(b, top, alias, fs) / fund).log10();
            let (bl, nv) = (db(&buf), db(&naive));
            assert!(bl < nv - 12.0, "{alias} Hz: blep {bl:.1} dB vs naive {nv:.1} dB");
        }
        // The harmonics themselves stay.
        assert!(20.0 * (tone(&buf, top, 3.0 * f0, fs) / fund).log10() > -10.5);
    }

    #[test]
    fn silence_and_volume() {
        let mut m = Mixer::new(40_000, 400, Wave::Square);
        m.set_voices(&[0, 0], 100);
        let mut buf = [0u16; 100];
        m.fill(&mut buf);
        assert!(buf.iter().all(|&s| s == 200));
        m.set_voices(&[1000], 50);
        m.fill(&mut buf);
        assert!(buf.iter().all(|&s| (99..=301).contains(&s)));
        // Above Nyquist: silent rather than aliased.
        m.set_voices(&[25_000], 100);
        m.fill(&mut buf);
        assert!(buf.iter().all(|&s| s == 200));
    }
}
