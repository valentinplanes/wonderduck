//! Hold ZL (L2) and press a face button to play an emotion gesture.
//!
//! ZL alone still works the mouth, but only after it has been held for `MOUTH_DELAY` with no face
//! button: a chord keeps the beak shut until ZL is let go, so a gesture does not open it first.

use std::time::{Duration, Instant};

use gilrs::Button;

/// Analog triggers count as held past half travel; a Joy-Con's ZL reads 0 or 1.
const HELD: f64 = 0.5;
/// How long ZL must be held alone before it opens the mouth.
const MOUTH_DELAY: Duration = Duration::from_millis(200);

/// The gesture for a face button, named by the label printed on the pad (see `by_label`).
pub fn gesture(button: Button) -> Option<&'static str> {
    match button {
        Button::South => Some("g_yes"),    // A
        Button::East => Some("g_no"),      // B
        Button::West => Some("g_laugh"),   // X
        Button::North => Some("g_curious"), // Y
        _ => None,
    }
}

#[derive(Default)]
pub struct ZlChord {
    since: Option<Instant>,
    chord: bool,
}

impl ZlChord {
    pub fn held(lt: f64) -> bool {
        lt > HELD
    }

    /// A face button went down while ZL was held.
    pub fn chord(&mut self) {
        self.chord = true;
    }

    /// Track ZL once per tick and return the trigger value the mouth should see.
    pub fn mouth(&mut self, lt: f64, now: Instant) -> f64 {
        if !Self::held(lt) {
            *self = Self::default();
            return lt;
        }
        let since = *self.since.get_or_insert(now);
        if self.chord || now.duration_since(since) < MOUTH_DELAY { 0.0 } else { lt }
    }
}

#[cfg(test)]
#[test]
fn a_chord_keeps_the_mouth_shut_until_zl_is_released() {
    let t = Instant::now();
    let mut zl = ZlChord::default();
    assert_eq!(zl.mouth(1.0, t), 0.0);
    zl.chord();
    assert_eq!(zl.mouth(1.0, t + Duration::from_secs(1)), 0.0);
    assert_eq!(zl.mouth(0.0, t + Duration::from_millis(1100)), 0.0);
    // ZL alone opens the mouth once the delay has passed.
    assert_eq!(zl.mouth(1.0, t + Duration::from_secs(2)), 0.0);
    assert_eq!(zl.mouth(1.0, t + Duration::from_millis(2250)), 1.0);
    assert_eq!(gesture(Button::South), Some("g_yes"));
    assert_eq!(gesture(Button::Start), None);
}
