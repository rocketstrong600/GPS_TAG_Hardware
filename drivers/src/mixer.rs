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
    /// Per-voice amplitude: `(acc * scale) >> 15` is the offset from centre.
    scale: i32,
}

impl Mixer {
    pub fn new(sample_hz: u32, top: u32, wave: Wave) -> Self {
        Self { sample_hz, top: top as i32, wave, phase: [0; VOICES], inc: [0; VOICES], scale: 0 }
    }

    /// Sets the voices' frequencies (0: silent; extra entries are ignored).
    /// The sounding voices share the full swing, so a chord is no louder
    /// than one note; `volume` (0-100) scales it.
    pub fn set_voices(&mut self, freqs: &[u16], volume: u8) {
        let mut sounding = 0;
        for v in 0..VOICES {
            let f = freqs.get(v).copied().unwrap_or(0);
            // Above Nyquist a voice would alias; leave it silent.
            let f = if u32::from(f) * 2 >= self.sample_hz { 0 } else { f };
            self.inc[v] = ((u64::from(f) << 32) / u64::from(self.sample_hz)) as u32;
            if f != 0 {
                sounding += 1;
            }
        }
        self.scale = if sounding == 0 { 0 } else { self.top / 2 * i32::from(volume.min(100)) / 100 / sounding };
    }

    /// Fills `out` with the next samples.
    pub fn fill(&mut self, out: &mut [u16]) {
        match self.wave {
            Wave::Square => self.fill_with(out, |p| if p & 0x8000_0000 != 0 { 32767 } else { -32767 }),
            Wave::Triangle => self.fill_with(out, |p| {
                let x = (p >> 16) as i32; // 0..65536
                if x < 32768 { 2 * x - 32767 } else { 2 * (65535 - x) - 32767 }
            }),
            Wave::Sine => self.fill_with(out, |p| i32::from(SINE[(p >> 24) as usize])),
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
        assert!(buf.iter().all(|&s| s == 0 || s == 400 || s == 399 || s == 1));
        let rising = buf.windows(2).filter(|w| w[0] < 200 && w[1] > 200).count();
        assert_eq!(rising, 10);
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
