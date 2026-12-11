//! Idle life for the third-person mode: what game animation calls idle animations, with
//! "fidgets" (occasional variants) and a procedural look-at. Untouched, the duck glances
//! around; left alone longer, it yawns (head back, beak open, a drowsy coo). Any input hands
//! the head straight back to the player.
//!
//! The glances only move the gaze sent to the head, never the gaze the body follows, so an
//! idle duck looks around without walking off.

/// Idle before the first glance, s.
const GLANCE_AFTER: f64 = 3.0;
/// Glance reach: yaw ±, pitch range, rad.
const GLANCE_YAW: f64 = 0.7;
const GLANCE_PITCH: (f64, f64) = (-0.15, 0.35);
/// Ease-out toward a glance target: time constant, s.
const GLANCE_TAU: f64 = 0.35;
/// Back to the player's gaze on input: time constant, s.
const RETURN_TAU: f64 = 0.12;
/// Yawn timing, s: first one after this much idle (random within), then again every so often.
const FIRST_YAWN: (f64, f64) = (60.0, 120.0);
const NEXT_YAWN: (f64, f64) = (90.0, 200.0);
/// The yawn: rise, hold, settle (s), how far the head tips back (rad), when the coo plays.
const YAWN_RISE: f64 = 1.4;
const YAWN_HOLD: f64 = 1.0;
const YAWN_SETTLE: f64 = 1.6;
const YAWN_PITCH: f64 = 0.55;
const YAWN_SOUND_AT: f64 = 0.5;

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct IdleOutput {
    /// Added to the player's gaze for the head only: [yaw, pitch], rad.
    pub gaze_offset: [f64; 2],
    /// Beak opening 0..1 the yawn asks for.
    pub mouth: f64,
    /// Play the yawn's coo this tick.
    pub sound: bool,
}

#[derive(Debug)]
pub struct IdleLife {
    rng: u64,
    idle_for: f64,
    offset: [f64; 2],
    target: [f64; 2],
    next_glance_at: f64,
    next_yawn_at: f64,
    /// Seconds into the current yawn.
    yawn: Option<f64>,
}

impl IdleLife {
    pub fn new(seed: u64) -> Self {
        let mut life = Self {
            rng: seed | 1,
            idle_for: 0.0,
            offset: [0.0; 2],
            target: [0.0; 2],
            next_glance_at: GLANCE_AFTER,
            next_yawn_at: 0.0,
            yawn: None,
        };
        life.next_yawn_at = life.uniform(FIRST_YAWN);
        life
    }

    fn uniform(&mut self, (low, high): (f64, f64)) -> f64 {
        // xorshift64: plenty for picking where a duck looks.
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 7;
        self.rng ^= self.rng << 17;
        low + (self.rng >> 11) as f64 / (1u64 << 53) as f64 * (high - low)
    }

    pub fn update(&mut self, active: bool, dt: f64) -> IdleOutput {
        let dt = dt.max(0.0);
        if active {
            self.idle_for = 0.0;
            self.yawn = None;
            self.target = [0.0; 2];
            self.next_glance_at = GLANCE_AFTER;
            self.next_yawn_at = self.uniform(FIRST_YAWN);
            self.ease(RETURN_TAU, dt);
            return IdleOutput { gaze_offset: self.offset, ..IdleOutput::default() };
        }
        self.idle_for += dt;

        let mut out = IdleOutput::default();
        if self.yawn.is_none() && self.idle_for >= self.next_yawn_at {
            self.yawn = Some(0.0);
        }
        let mut yawn_pitch = 0.0;
        if let Some(t) = self.yawn {
            let t2 = t + dt;
            out.sound = t < YAWN_SOUND_AT && t2 >= YAWN_SOUND_AT;
            let envelope = yawn_envelope(t2);
            out.mouth = envelope;
            yawn_pitch = YAWN_PITCH * envelope;
            self.target = [0.0; 2]; // a yawn faces ahead
            if t2 >= YAWN_RISE + YAWN_HOLD + YAWN_SETTLE {
                self.yawn = None;
                self.next_yawn_at = self.idle_for + self.uniform(NEXT_YAWN);
                self.next_glance_at = self.idle_for + self.uniform((1.5, 3.0));
            } else {
                self.yawn = Some(t2);
            }
        } else if self.idle_for >= self.next_glance_at {
            // Now and then back to centre, otherwise somewhere new.
            self.target = if self.uniform((0.0, 1.0)) < 0.3 {
                [0.0; 2]
            } else {
                [self.uniform((-GLANCE_YAW, GLANCE_YAW)), self.uniform(GLANCE_PITCH)]
            };
            self.next_glance_at = self.idle_for + self.uniform((2.0, 6.0));
        }
        self.ease(GLANCE_TAU, dt);
        out.gaze_offset = [self.offset[0], self.offset[1] + yawn_pitch];
        out
    }

    fn ease(&mut self, tau: f64, dt: f64) {
        let k = 1.0 - (-dt / tau).exp();
        for (offset, target) in self.offset.iter_mut().zip(self.target) {
            *offset += (target - *offset) * k;
        }
    }
}

/// 0 → 1 over the rise, held, back to 0 over the settle, eased at both ends.
fn yawn_envelope(t: f64) -> f64 {
    let smooth = |x: f64| {
        let x = x.clamp(0.0, 1.0);
        x * x * (3.0 - 2.0 * x)
    };
    if t < YAWN_RISE {
        smooth(t / YAWN_RISE)
    } else if t < YAWN_RISE + YAWN_HOLD {
        1.0
    } else {
        1.0 - smooth((t - YAWN_RISE - YAWN_HOLD) / YAWN_SETTLE)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const DT: f64 = 0.02;

    fn run(life: &mut IdleLife, seconds: f64, active: bool) -> Vec<IdleOutput> {
        (0..(seconds / DT) as usize).map(|_| life.update(active, DT)).collect()
    }

    #[test]
    fn still_while_driven_then_glances_within_reach() {
        let mut life = IdleLife::new(42);
        assert!(run(&mut life, 5.0, true).iter().all(|o| o.gaze_offset == [0.0; 2]));
        let idle = run(&mut life, 30.0, false);
        assert!(idle[..(2.9 / DT) as usize].iter().all(|o| o.gaze_offset == [0.0; 2]));
        let moved = idle.iter().filter(|o| o.gaze_offset[0].abs() > 0.05).count();
        assert!(moved > 0);
        assert!(idle.iter().all(|o| o.gaze_offset[0].abs() <= GLANCE_YAW + 1e-9));
    }

    #[test]
    fn yawns_once_with_one_coo_then_input_takes_over() {
        let mut life = IdleLife::new(7);
        let out = run(&mut life, FIRST_YAWN.1 + YAWN_RISE + YAWN_HOLD + YAWN_SETTLE + 1.0, false);
        assert_eq!(out.iter().filter(|o| o.sound).count(), 1);
        let peak = out.iter().map(|o| o.mouth).fold(0.0, f64::max);
        assert!((peak - 1.0).abs() < 1e-9);
        assert_eq!(out.last().unwrap().mouth, 0.0);
        // Input mid-idle: offset heads home fast, no mouth.
        let back = run(&mut life, 1.0, true);
        assert!(back.last().unwrap().gaze_offset.iter().all(|v| v.abs() < 0.01));
        assert!(back.iter().all(|o| o.mouth == 0.0 && !o.sound));
    }
}
