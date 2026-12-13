//! Emotion calls and babble, on the bank's own voice (`voices::voice`), so they can never
//! drift from the duck's timbre.
//!
//! The mapping follows what listeners read in animal calls across species (Briefer 2012,
//! Filippi et al. 2017, Korcsok et al. 2020): arousal raises the pitch, widens the range,
//! brightens the timbre and speeds the calls up; positive calls are shorter, negative ones
//! longer and harsher. Register stays within a few semitones of the duck's own pitch centre:
//! one voice, many moods.
//!
//! `babble` is grammelot in duck: the text only sets the rhythm (syllables, word gaps, French
//! final-syllable stress) and the melody (statement fall, question rise, exclamation arch,
//! continuation rise at commas). No words are spoken.

use crate::personality::Personality;
use crate::rng::Rng;
use crate::synth as s;
use crate::voices::voice;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Mood {
    Happy,
    Excited,
    Content,
    Curious,
    Surprised,
    Sad,
    Annoyed,
    Sleepy,
}

pub const MOODS: [(&str, Mood); 8] = [
    ("happy", Mood::Happy),
    ("excited", Mood::Excited),
    ("content", Mood::Content),
    ("curious", Mood::Curious),
    ("surprised", Mood::Surprised),
    ("sad", Mood::Sad),
    ("annoyed", Mood::Annoyed),
    ("sleepy", Mood::Sleepy),
];

impl Mood {
    /// (arousal, valence), both -1..1.
    fn affect(self) -> (f64, f64) {
        match self {
            Mood::Happy => (0.4, 0.8),
            Mood::Excited => (1.0, 0.7),
            Mood::Content => (-0.5, 0.6),
            Mood::Curious => (0.2, 0.2),
            Mood::Surprised => (0.8, 0.0),
            Mood::Sad => (-0.6, -0.8),
            Mood::Annoyed => (0.5, -0.7),
            Mood::Sleepy => (-1.0, 0.1),
        }
    }

    fn name(self) -> &'static str {
        MOODS
            .iter()
            .find(|(_, m)| *m == self)
            .map_or("mood", |(n, _)| n)
    }
}

fn st(x: f64) -> f64 {
    2f64.powf(x / 12.0)
}

/// The duck's voice, coloured by affect but keeping its identity (same harmonics recipe).
fn affect_voice(p: &Personality, a: f64, v: f64) -> Personality {
    let mut q = *p;
    q.brightness = (p.brightness + 0.25 * a).clamp(0.0, 0.8);
    // Negative and aroused = harsher buzz; content = smoother.
    q.quackiness = (p.quackiness * (1.0 - 0.35 * v.max(0.0)) + 0.4 * (-v).max(0.0) * a.max(0.0))
        .clamp(0.1, 1.0);
    q.breath = p.breath + 0.10 * (-a).max(0.0);
    q.vibrato_depth = p.vibrato_depth * (1.0 + 0.6 * (-v).max(0.0));
    q
}

/// One syllable: pitch through `points` (fraction of duration, semitones re f0).
fn syllable(
    q: &Personality,
    rng: &mut Rng,
    f0: f64,
    dur: f64,
    points: &[(f64, f64)],
    soft: bool,
    am_scale: f64,
) -> Vec<f32> {
    let t = s::t_axis(dur);
    let pts: Vec<(f64, f64)> = points.iter().map(|&(x, y)| (x * dur, f0 * st(y))).collect();
    let freq = s::lerp(&t, &pts);
    let env = if soft {
        s::bell(&t, dur * 0.25, dur * 0.45)
    } else {
        s::expdecay(
            &t,
            crate::voices::attack(q, dur, 1.0).min(0.012),
            dur * 0.55,
        )
    };
    voice(q, &t, &freq, rng, am_scale, 1.0)
        .iter()
        .zip(&env)
        .map(|(&x, &e)| x * e)
        .collect()
}

fn silence(sig: &mut Vec<f32>, secs: f64) {
    sig.extend(std::iter::repeat_n(0.0, (secs * f64::from(s::SR)) as usize));
}

/// A short soft inhale: the puppet breathes before it speaks.
fn inhale(q: &Personality, rng: &mut Rng, secs: f64, level: f32) -> Vec<f32> {
    let t = s::t_axis(secs);
    let env = s::bell(&t, secs * 0.6, secs * 0.3);
    let noise = s::pink_noise(t.len(), rng);
    let _ = q;
    noise
        .iter()
        .zip(&env)
        .map(|(&n, &e)| level * n * e)
        .collect()
}

/// A wordless emotional call. Deterministic per (seed, mood, variant).
pub fn call(p: &Personality, mood: Mood, variant: u32) -> Vec<f32> {
    let mut rng = p.variant_rng(&format!("vocal-{}", mood.name()), variant);
    let (a, v) = mood.affect();
    let q = affect_voice(p, a, v);
    let f0 = p.pitch_center_hz * st(3.5 * a + 1.0 * v + rng.uniform(-0.7, 0.7));
    let range = 2.0 + 5.0 * a.max(0.0) + 1.0 * v.max(0.0);
    let rate = 1.0 + 0.5 * a;
    // Positive = shorter (Korcsok 2020); low arousal = slower.
    let base = 0.16 / (p.speed * rate) * (1.0 - 0.3 * v);
    let bend = p.glide_bias.signum() * 0.5 + rng.uniform(-0.5, 0.5);
    let mut sig = Vec::new();
    let push = |sig: &mut Vec<f32>, syl: Vec<f32>, gap: f64| {
        sig.extend(syl);
        silence(sig, gap);
    };
    match mood {
        Mood::Happy => {
            let n = 2 + rng.integers(0, 2) as usize;
            for i in 0..n {
                let x = i as f64 / (n - 1).max(1) as f64;
                let lvl = range * (0.8 * (std::f64::consts::PI * x).sin() - 0.2 * x);
                let d = base * rng.uniform(0.85, 1.15) * if i == n - 1 { 1.3 } else { 1.0 };
                let syl = syllable(
                    &q,
                    &mut rng,
                    f0,
                    d,
                    &[(0.0, lvl - 1.0), (0.3, lvl + 1.0 + bend), (1.0, lvl)],
                    false,
                    1.0,
                );
                push(&mut sig, syl, rng.uniform(0.04, 0.07));
            }
        }
        Mood::Excited => {
            sig = inhale(&q, &mut rng, 0.12, 0.05);
            let n = 3 + rng.integers(0, 3) as usize;
            for i in 0..n {
                let lvl =
                    range * (0.3 + 0.7 * i as f64 / n as f64) * if i % 2 == 1 { 0.75 } else { 1.0 };
                let d = base * rng.uniform(0.8, 1.1);
                let syl = syllable(
                    &q,
                    &mut rng,
                    f0,
                    d,
                    &[(0.0, lvl - 2.0), (0.35, lvl + 1.5), (1.0, lvl - 0.5)],
                    false,
                    1.0,
                );
                push(&mut sig, syl, rng.uniform(0.025, 0.05));
            }
        }
        Mood::Content => {
            let d = base * 2.2;
            let syl = syllable(
                &q,
                &mut rng,
                f0,
                d,
                &[(0.0, -0.5), (0.4, 0.8), (1.0, -1.5)],
                true,
                0.4,
            );
            push(&mut sig, syl, 0.0);
        }
        Mood::Curious => {
            if rng.random() < 0.5 {
                let syl = syllable(
                    &q,
                    &mut rng,
                    f0,
                    base * 0.8,
                    &[(0.0, 0.0), (1.0, -0.5)],
                    false,
                    0.8,
                );
                push(&mut sig, syl, rng.uniform(0.05, 0.08));
            }
            let d = base * 1.9;
            let syl = syllable(
                &q,
                &mut rng,
                f0,
                d,
                &[(0.0, -1.0), (0.4, -0.5), (1.0, range + 2.5)],
                false,
                0.6,
            );
            push(&mut sig, syl, 0.0);
        }
        Mood::Surprised => {
            let mut pre = inhale(&q, &mut rng, 0.09, 0.07);
            let d = base * 1.3;
            pre.extend(syllable(
                &q,
                &mut rng,
                f0,
                d,
                &[(0.0, 0.0), (0.12, range + 3.0), (1.0, range)],
                false,
                0.8,
            ));
            sig = pre;
        }
        Mood::Sad => {
            let n = 1 + rng.integers(0, 2) as usize;
            for i in 0..n {
                let top = -1.5 * i as f64;
                let d = base * rng.uniform(2.2, 2.8);
                let syl = syllable(
                    &q,
                    &mut rng,
                    f0,
                    d,
                    &[(0.0, top), (0.25, top + 0.6), (1.0, top - 3.0)],
                    true,
                    0.7,
                );
                push(&mut sig, syl, rng.uniform(0.12, 0.2));
            }
        }
        Mood::Annoyed => {
            let n = 2 + rng.integers(0, 2) as usize;
            for _ in 0..n {
                let d = base * rng.uniform(0.7, 0.9);
                let mut syl = syllable(
                    &q,
                    &mut rng,
                    f0 * st(-4.0),
                    d,
                    &[(0.0, 0.5), (1.0, -1.5)],
                    false,
                    1.3,
                );
                for x in syl.iter_mut() {
                    *x += 0.08 * rng.standard_normal() * x.abs(); // rasp
                }
                push(&mut sig, syl, rng.uniform(0.03, 0.05));
            }
        }
        Mood::Sleepy => {
            let d = 1.1 / p.speed * rng.uniform(0.9, 1.2);
            let syl = syllable(
                &q,
                &mut rng,
                f0,
                d,
                &[(0.0, -1.0), (0.3, 1.5), (1.0, -6.0)],
                true,
                0.3,
            );
            sig = inhale(&q, &mut rng, 0.35, 0.06);
            sig.extend(syl);
        }
    }
    let quiet = matches!(mood, Mood::Content | Mood::Sad | Mood::Sleepy);
    s::normalise(&mut sig, if quiet { -6.0 } else { -3.0 });
    sig
}

const VOWELS: &str = "aeiouyàâäéèêëîïôöùûüœæ";

/// French-ish syllable count: vowel groups, minus a mute final e.
fn syllables(word: &str) -> usize {
    let w: Vec<char> = word
        .to_lowercase()
        .chars()
        .filter(|c| c.is_alphabetic())
        .collect();
    let mut n = 0;
    let mut prev = false;
    for &c in &w {
        let vow = VOWELS.contains(c);
        if vow && !prev {
            n += 1;
        }
        prev = vow;
    }
    let s: String = w.iter().collect();
    if n > 1 && (s.ends_with('e') || s.ends_with("es") || s.ends_with("ent")) {
        n -= 1;
    }
    n.max(usize::from(!w.is_empty()))
}

/// Wordless speech with the rhythm and melody of `text`.
pub fn babble(p: &Personality, text: &str, mood: Mood, variant: u32) -> Vec<f32> {
    let mut rng = p.variant_rng(&format!("babble-{text}"), variant);
    let (a, v) = mood.affect();
    let q = affect_voice(p, a, v);
    let f0 = p.pitch_center_hz * st(3.0 * a + 1.0 * v);
    let range = 2.5 + 4.0 * a.max(0.0);
    let syl_base = 0.13 / (p.speed * (1.0 + 0.35 * a));
    let t = text.trim();
    let ending = if t.ends_with('?') {
        '?'
    } else if t.ends_with("...") || t.ends_with('…') {
        '…'
    } else if t.ends_with('!') {
        '!'
    } else {
        '.'
    };
    // (syllable count, ends a comma group)
    let words: Vec<(usize, bool)> = t
        .split_whitespace()
        .map(|w| (syllables(w), w.ends_with(',')))
        .filter(|(n, _)| *n > 0)
        .collect();
    let total: usize = words.iter().map(|(n, _)| n).sum::<usize>().max(1);
    let mut sig = inhale(&q, &mut rng, 0.14, 0.04);
    let mut k = 0;
    for (wi, &(n, comma)) in words.iter().enumerate() {
        let last_word = wi == words.len() - 1;
        for j in 0..n {
            let x = k as f64 / (total - 1).max(1) as f64;
            let final_syl = last_word && j == n - 1;
            let group_end = j == n - 1 && (comma || last_word);
            // Phrase melody: gentle declination plus a little wander.
            let mut lvl = -2.0 * x + rng.uniform(-0.8, 0.8) + 0.6 * (k % 2) as f64;
            let mut shape = [(0.0, 0.0), (0.3, 0.8), (1.0, -0.3)];
            if ending == '!' {
                lvl += range * (std::f64::consts::PI * x).sin();
            }
            if comma && j == n - 1 {
                shape = [(0.0, 0.0), (0.5, 0.5), (1.0, 2.5)]; // French continuation rise
            }
            if final_syl {
                shape = match ending {
                    '?' => [(0.0, 0.0), (0.3, 1.0), (1.0, range + 3.0)],
                    '!' => [(0.0, 1.0), (0.25, 2.5), (1.0, -2.0)],
                    '…' => [(0.0, -1.0), (0.3, -0.5), (1.0, -5.0)],
                    _ => [(0.0, 0.0), (0.3, 0.5), (1.0, -3.0)],
                };
            }
            // French stresses the last syllable of each group: longer.
            let d = syl_base * rng.uniform(0.8, 1.2) * if group_end { 1.7 } else { 1.0 };
            let pts: Vec<(f64, f64)> = shape.iter().map(|&(x, y)| (x, y + lvl)).collect();
            sig.extend(syllable(&q, &mut rng, f0, d, &pts, false, 0.9));
            let gap = if j < n - 1 {
                rng.uniform(0.01, 0.025)
            } else if comma {
                rng.uniform(0.14, 0.2)
            } else {
                rng.uniform(0.035, 0.065)
            };
            silence(&mut sig, gap);
            k += 1;
        }
    }
    s::normalise(&mut sig, -3.0);
    sig
}

/// Bank babble: the rhythm of a made-up phrase of 3–10 syllables, split into words of one
/// to three, so each variant has its own length and shape. `ending` is `'.'`, `'?'` or `'!'`.
pub fn babble_phrase(p: &Personality, ending: char, mood: Mood, variant: u32) -> Vec<f32> {
    let mut rng = p.variant_rng(&format!("babble-bank-{ending}"), variant);
    let mut left = rng.integers(3, 11) as usize;
    let mut words = Vec::new();
    while left > 0 {
        let k = (1 + rng.integers(0, 3) as usize).min(left);
        words.push("pa".repeat(k));
        left -= k;
    }
    babble(p, &format!("{} {ending}", words.join(" ")), mood, variant)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn french_syllables() {
        assert_eq!(syllables("Bonjour"), 2);
        assert_eq!(syllables("canard"), 2);
        assert_eq!(syllables("petite"), 2);
        assert_eq!(syllables("génial"), 2); // "ia" is one vowel group: close enough
        assert_eq!(syllables("y"), 1);
    }

    #[test]
    fn deterministic_and_non_silent() {
        let p = Personality::from_seed(2_819_747_950);
        for (_, m) in MOODS {
            let a = call(&p, m, 3);
            assert_eq!(a, call(&p, m, 3));
            assert!(a.iter().any(|x| x.abs() > 0.5));
        }
        let b = babble(&p, "Tu veux jouer avec moi ?", Mood::Curious, 0);
        assert!(babble_phrase(&p, '?', Mood::Curious, 4).len() > s::SR as usize / 2);
        assert!(b.len() > s::SR as usize / 2);
    }
}
