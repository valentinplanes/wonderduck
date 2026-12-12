//! Emotions: a head timeline with a sound, played by name through `robot.do`.
//!
//! Ported from upstream `pollen-robotics/microduck` (`robotd/src/emotion.rs`). The keyframes are
//! the format of `pollen-robotics/microduck_emotions`, read as they are:
//!
//! ```json
//! {"keyframes": [{"t": 0.0, "neck": 0.0, "head_pitch": 0.1, "head_yaw": 0.0, "head_roll": 0.0}, ...]}
//! ```
//!
//! An emotion is `<name>.json` with `<name>.wav` beside it as its sound, both in
//! [`EMOTIONS_DIR`]. A file with a top-level `"gestures"` map instead (`gestures.json`) holds
//! several at once, each `{"keys": [...], "sound": "<voice-bank tag>"}`; those are named
//! `g_<name>` so they cannot shadow an emotion of the same name.
//!
//! **It drives the policy's head command, nothing else.** While it plays, the head command comes
//! from the keyframes, exactly as if a client sent `robot.head` every tick. So it reaches the
//! motors through the same policy, smoothing and safety as a stick does, the legs keep doing what
//! they were doing, and anything that takes the head away (a fall, a skill, a stop, tracking)
//! ends it.
//!
//! What upstream plays and this does not: the body pose (`body_pitch`, `body_z`), the mouth and
//! `"skill": "sit"`. They are read and ignored. Hiwonder's loop treats an active body pose as a
//! mode of its own (it cancels velocity motion and takes the head over), so an emotion that set
//! it could not run on top of walking.
//!
//! Head values are deltas from the home pose, radians, `head_pitch` > 0 is beak down. A missing
//! field is 0, and the emotion ends at the last keyframe. Values are clamped at load so that home
//! plus delta stays inside [`JOINT_LIMITS`]; upstream's `curious` and `mock` roll the head further
//! than this robot's ±17°.

use std::collections::BTreeMap;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Instant;

use duck_control::DEFAULT_POSITION;
use duck_control::model::JOINT_LIMITS;
use serde::Deserialize;

// ponytail: fixed directory, read once at startup. Make it an `[emotions] dir` param, layered on
// a set shipped in the release as upstream does, once the release script packages them.
pub const EMOTIONS_DIR: &str = "/var/lib/robot/emotions";

/// Index of `neck_pitch` in the joint arrays; the four head joints follow in the head command's
/// order (neck_pitch, head_pitch, head_yaw, head_roll).
const NECK_INDEX: usize = 5;

/// Voice-bank tags a gesture may name. One-shots only: `wheee` is a held ride and `mouth` a
/// playlist, neither of which is a sound to fire once.
const SOUND_TAGS: [&str; 6] = ["alarm", "greet", "inquire", "peck", "chirp", "coo"];

/// One keyframe as the file has it. Fields this player has no use for are ignored.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(default)]
struct Key {
    t: f64,
    neck: f64,
    head_pitch: f64,
    head_yaw: f64,
    head_roll: f64,
}

#[derive(Debug, Default, Deserialize)]
#[serde(default)]
struct File {
    keyframes: Vec<Key>,
    gestures: BTreeMap<String, Gesture>,
}

#[derive(Debug, Deserialize)]
struct Gesture {
    keys: Vec<Key>,
    #[serde(default)]
    sound: Option<String>,
}

/// An emotion's sound, played from its start.
#[derive(Debug, Clone, PartialEq)]
pub enum Sound {
    /// A wav of its own.
    File(PathBuf),
    /// A random wav from this voice-bank tag.
    Tag(&'static str),
}

/// One emotion, loaded.
#[derive(Debug)]
pub struct Emotion {
    /// Time and head command (neck_pitch, head_pitch, head_yaw, head_roll), within joint limits.
    keys: Vec<(f64, [f64; 4])>,
    sound: Option<Sound>,
}

impl Emotion {
    /// Refused rather than repaired: keyframes out of order or a value that is not a number
    /// would move the head somewhere nobody designed. Out of this robot's travel is different:
    /// that is clamped, the same thing the safety layer would do to it further down.
    fn new(keys: Vec<Key>, sound: Option<Sound>) -> Result<Self, String> {
        if keys.is_empty() {
            return Err("no keyframes".to_owned());
        }
        let mut out = Vec::with_capacity(keys.len());
        for (i, k) in keys.iter().enumerate() {
            let mut head = [k.neck, k.head_pitch, k.head_yaw, k.head_roll];
            if !k.t.is_finite() || head.iter().any(|v| !v.is_finite()) {
                return Err(format!("keyframe {i} has a value that is not a number"));
            }
            if i > 0 && k.t <= keys[i - 1].t {
                return Err(format!("keyframe {i} is not after the one before it"));
            }
            for (j, v) in head.iter_mut().enumerate() {
                let (lower, upper) = JOINT_LIMITS[NECK_INDEX + j];
                let home = DEFAULT_POSITION[NECK_INDEX + j];
                *v = v.clamp(lower - home, upper - home);
            }
            out.push((k.t, head));
        }
        Ok(Self { keys: out, sound })
    }

    pub fn sound(&self) -> Option<&Sound> {
        self.sound.as_ref()
    }

    /// The head command `t` seconds in, interpolated between keyframes, or `None` past the last.
    pub fn frame_at(&self, t: f64) -> Option<[f64; 4]> {
        let last = self.keys.last()?;
        if t > last.0 {
            return None;
        }
        let next = self.keys.partition_point(|k| k.0 < t);
        let (a, b) = match next {
            0 => (&self.keys[0], &self.keys[0]),
            i => (&self.keys[i - 1], &self.keys[i]),
        };
        let w = if b.0 > a.0 { (t - a.0) / (b.0 - a.0) } else { 0.0 };
        Some(std::array::from_fn(|j| a.1[j] + (b.1[j] - a.1[j]) * w))
    }
}

/// Every emotion one file holds: itself, named after the file, or each gesture of a bundle.
fn parse(text: &str, stem: &str, wav: Option<PathBuf>) -> Result<Vec<(String, Emotion)>, String> {
    let file: File = serde_json::from_str(text).map_err(|e| e.to_string())?;
    if file.gestures.is_empty() {
        return Ok(vec![(stem.to_owned(), Emotion::new(file.keyframes, wav.map(Sound::File))?)]);
    }
    file.gestures
        .into_iter()
        .map(|(name, gesture)| {
            // An unknown tag is a silent gesture, not a refused one: the motion is the point.
            let sound = gesture.sound.as_deref().and_then(|tag| {
                SOUND_TAGS.iter().find(|known| **known == tag).copied().map(Sound::Tag)
            });
            let emotion = Emotion::new(gesture.keys, sound).map_err(|e| format!("{name}: {e}"))?;
            Ok((format!("g_{name}"), emotion))
        })
        .collect()
}

/// Every emotion this robot has, by name. Read once at startup, like the policies.
#[derive(Debug, Default)]
pub struct Library(Vec<(String, Arc<Emotion>)>);

impl Library {
    /// Every `*.json` in `dir`, with the `.wav` of the same name when there is one.
    ///
    /// A directory that is not there is a robot with no emotions, not a fault. A file that will
    /// not parse is skipped with a warning naming it, so one bad file does not cost the others.
    pub fn load(dir: &Path) -> Self {
        let entries = match std::fs::read_dir(dir) {
            Ok(entries) => entries,
            Err(e) => {
                if e.kind() != std::io::ErrorKind::NotFound {
                    tracing::warn!(dir = %dir.display(), error = %e, "emotions not read");
                }
                return Self::default();
            }
        };
        let mut files: Vec<PathBuf> = entries
            .filter_map(|e| Some(e.ok()?.path()))
            .filter(|p| p.extension().is_some_and(|x| x == "json"))
            .collect();
        files.sort();
        let mut emotions = Vec::new();
        for path in files {
            let Some(stem) = path.file_stem().and_then(|s| s.to_str()) else {
                continue;
            };
            let wav = path.with_extension("wav");
            let wav = wav.is_file().then_some(wav);
            match std::fs::read_to_string(&path)
                .map_err(|e| e.to_string())
                .and_then(|text| parse(&text, stem, wav))
            {
                Ok(found) => emotions.extend(found.into_iter().map(|(n, e)| (n, Arc::new(e)))),
                Err(e) => {
                    tracing::warn!(file = %path.display(), error = %e, "emotion skipped")
                }
            }
        }
        if !emotions.is_empty() {
            let names: Vec<&str> = emotions.iter().map(|(n, _)| n.as_str()).collect();
            tracing::info!(dir = %dir.display(), emotions = ?names, "emotions loaded");
        }
        Self(emotions)
    }

    pub fn get(&self, name: &str) -> Option<&Arc<Emotion>> {
        self.0.iter().find(|(n, _)| n == name).map(|(_, e)| e)
    }

    pub fn names(&self) -> impl Iterator<Item = &str> {
        self.0.iter().map(|(n, _)| n.as_str())
    }
}

/// The emotion being played.
#[derive(Debug)]
pub struct Playing {
    pub name: String,
    emotion: Arc<Emotion>,
    since: Instant,
}

impl Playing {
    pub fn start(name: &str, emotion: Arc<Emotion>, now: Instant) -> Self {
        Self {
            name: name.to_owned(),
            emotion,
            since: now,
        }
    }

    /// This tick's head command, or `None` once it is over.
    pub fn frame(&self, now: Instant) -> Option<[f64; 4]> {
        self.emotion
            .frame_at(now.duration_since(self.since).as_secs_f64())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn emotion(json: &str) -> Emotion {
        let mut found = parse(json, "test", None).expect("valid");
        assert_eq!(found.len(), 1);
        found.remove(0).1
    }

    /// A scratch directory of this test's own; no `tempfile` in this workspace.
    fn scratch(name: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("emotion-{}-{name}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn shipped() -> PathBuf {
        Path::new(env!("CARGO_MANIFEST_DIR")).join("emotions")
    }

    #[test]
    fn frames_interpolate_between_keyframes_and_end_after_the_last() {
        let e = emotion(
            r#"{"keyframes": [{"t": 0.0, "head_pitch": 0.0, "head_yaw": 0.2},
                              {"t": 0.1, "head_pitch": 0.4, "head_yaw": -0.2}]}"#,
        );
        let mid = e.frame_at(0.05).expect("playing");
        assert!((mid[1] - 0.2).abs() < 1e-9);
        assert!(mid[2].abs() < 1e-9);
        assert!((e.frame_at(0.025).expect("playing")[1] - 0.1).abs() < 1e-9);
        assert_eq!(e.frame_at(0.0).expect("first keyframe"), [0.0, 0.0, 0.2, 0.0]);
        assert_eq!(e.frame_at(0.1).expect("last keyframe")[1], 0.4);
        assert_eq!(e.frame_at(0.11), None, "over after the last keyframe");
    }

    /// The format is the emotions repo's, which carries fields this player has no use for
    /// (`twist`, `soften`, `relax`, the body and the mouth). None may refuse a file.
    #[test]
    fn unknown_fields_are_ignored_and_missing_ones_are_zero() {
        let e = emotion(
            r#"{"step_s": 0.1, "keyframes": [{"t": 0.0, "twist": [0, 0, 0], "soften": false,
                 "relax": false, "body_z": -0.01, "mouth": 1.0, "skill": "sit", "head_yaw": 0.3}]}"#,
        );
        assert_eq!(e.frame_at(0.0).expect("playing"), [0.0, 0.0, 0.3, 0.0]);
    }

    #[test]
    fn a_file_out_of_order_or_empty_is_refused() {
        assert!(parse(r#"{"keyframes": []}"#, "x", None).is_err());
        assert!(
            parse(r#"{"keyframes": [{"t": 0.2}, {"t": 0.1}]}"#, "x", None).is_err(),
            "keyframes out of order would play backwards"
        );
        assert!(parse(r#"{"gestures": {"bad": {"keys": []}}}"#, "x", None).is_err());
    }

    #[test]
    fn a_keyframe_past_the_joint_travel_is_clamped_to_it() {
        let e = emotion(r#"{"keyframes": [{"t": 0.0, "head_roll": 1.0, "neck": 3.0}]}"#);
        let head = e.frame_at(0.0).unwrap();
        assert_eq!(head[3], JOINT_LIMITS[8].1 - DEFAULT_POSITION[8]);
        assert_eq!(head[0], JOINT_LIMITS[5].1 - DEFAULT_POSITION[5]);
    }

    #[test]
    fn a_bundle_holds_several_gestures_with_bank_sounds() {
        let found = parse(
            r#"{"format": "x", "gestures": {
                 "yes": {"sound": "chirp", "keys": [{"t": 0}, {"t": 0.2, "head_pitch": 0.3}], "duration_s": 0.2},
                 "laugh": {"sound": "wheee", "keys": [{"t": 0}]},
                 "thinking": {"sound": null, "keys": [{"t": 0}]}}}"#,
            "gestures",
            None,
        )
        .expect("valid");
        let names: Vec<&str> = found.iter().map(|(n, _)| n.as_str()).collect();
        assert_eq!(names, ["g_laugh", "g_thinking", "g_yes"]);
        assert_eq!(found[0].1.sound(), None, "a held ride is not a one-shot");
        assert_eq!(found[1].1.sound(), None);
        assert_eq!(found[2].1.sound(), Some(&Sound::Tag("chirp")));
    }

    #[test]
    fn the_library_reads_a_directory_and_pairs_each_wav() {
        let dir = scratch("library");
        let key = r#"{"keyframes": [{"t": 0.0}]}"#;
        std::fs::write(dir.join("yes.json"), key).unwrap();
        std::fs::write(dir.join("yes.wav"), b"RIFF").unwrap();
        std::fs::write(dir.join("quiet.json"), key).unwrap();
        std::fs::write(dir.join("broken.json"), "{").unwrap();
        let library = Library::load(&dir);
        assert_eq!(library.names().collect::<Vec<_>>(), ["quiet", "yes"]);
        assert_eq!(
            library.get("yes").unwrap().sound(),
            Some(&Sound::File(dir.join("yes.wav")))
        );
        assert_eq!(library.get("quiet").unwrap().sound(), None);
        assert!(Library::load(&dir.join("absent")).names().next().is_none());
        std::fs::remove_dir_all(&dir).unwrap();
    }

    /// Every file in `robotd/emotions/` is one robotd plays: the 13 upstream emotions, each with
    /// its wav, and the 18 gestures of `gestures.json`.
    #[test]
    fn the_shipped_emotions_and_gestures_all_load() {
        let library = Library::load(&shipped());
        let mut names: Vec<&str> = library.names().collect();
        names.sort();
        let emotions = [
            "angry", "curious", "defiant", "devastated", "excited", "impatient", "laugh", "mmh",
            "mock", "no", "sad", "yes", "yes_fast",
        ];
        let gestures = [
            "g_curious", "g_disappointed", "g_dunno", "g_greeting", "g_laugh", "g_listening",
            "g_maybe", "g_no", "g_no_firm", "g_please", "g_proud", "g_shy", "g_sigh", "g_sly",
            "g_surprised", "g_thinking", "g_yes", "g_yes_eager",
        ];
        let mut wanted: Vec<&str> = emotions.iter().chain(&gestures).copied().collect();
        wanted.sort();
        assert_eq!(names, wanted);
        for name in emotions {
            let sound = library.get(name).unwrap().sound();
            assert!(matches!(sound, Some(Sound::File(_))), "{name} has no wav");
        }
        assert_eq!(library.get("g_yes").unwrap().sound(), Some(&Sound::Tag("chirp")));
    }

    /// Played at the control rate and finer, no shipped emotion or gesture ever asks a head
    /// joint for an angle outside its travel.
    #[test]
    fn every_commanded_head_angle_stays_within_the_joint_limits() {
        let library = Library::load(&shipped());
        assert_eq!(library.names().count(), 31);
        for (name, e) in &library.0 {
            let end = e.keys.last().unwrap().0;
            assert!(end > 0.0 && e.frame_at(end).is_some(), "{name} does not play");
            let mut t = 0.0;
            while let Some(head) = e.frame_at(t) {
                for (j, delta) in head.iter().enumerate() {
                    let (lower, upper) = JOINT_LIMITS[NECK_INDEX + j];
                    let angle = DEFAULT_POSITION[NECK_INDEX + j] + delta;
                    assert!(
                        (lower - 1e-9..=upper + 1e-9).contains(&angle),
                        "{name} at {t:.3}s: joint {} asked for {angle}",
                        duck_control::model::JOINT_NAMES[NECK_INDEX + j]
                    );
                }
                t += 0.005;
            }
            assert!(t > end, "{name} ended early");
        }
    }
}
