//! Emotions: a head and body-pose timeline with a sound, played by name through `robot.do`.
//!
//! Ported from upstream `pollen-robotics/microduck` (`robotd/src/emotion.rs`). The keyframes are
//! the format of `pollen-robotics/microduck_emotions`, read as they are:
//!
//! ```json
//! {"keyframes": [{"t": 0.0, "neck": 0.0, "head_pitch": 0.1, "head_yaw": 0.0, "head_roll": 0.0,
//!                 "body_z": 0.0, "body_roll": 0.0, "body_pitch": 0.0}, ...]}
//! ```
//!
//! An emotion is `<name>.json` with `<name>.wav` beside it as its sound, both in
//! [`EMOTIONS_DIR`]. A file with a top-level `"gestures"` map instead (`gestures.json`) holds
//! several at once, each `{"keys": [...], "sound": "<voice-bank tag>"}`; those are named after
//! the file's first letter (`gestures.json` gives `g_<name>`, `dances.json` gives `d_<name>`) so
//! they cannot shadow an emotion of the same name.
//!
//! **It drives the policy's commands, nothing below them.** While it plays, the head command
//! comes from the keyframes, exactly as if a client sent `robot.head` every tick. So it reaches
//! the motors through the same policy, smoothing and safety as a stick does, and anything that
//! takes the head away (a fall, a skill, a stop, tracking) ends it.
//!
//! **The body channels play only through the policy that follows them** ([`BODY_POLICY`]): they
//! fill the body-pose command slots (z, roll, pitch) that `robot.pose` fills. Under any other
//! policy the same animation plays its head alone; the walking network was trained with those
//! slots at weight zero. The twist stays the clients', so a robot asked to walk leaves the stand
//! policy and the body channels stop until it stands again.
//!
//! What upstream plays and this does not: the mouth and `"skill": "sit"`. They are read and
//! ignored.
//!
//! Head values are deltas from the home pose, radians, `head_pitch` > 0 is beak down. A missing
//! field is 0, and the emotion ends at the last keyframe. Values are clamped at load so that home
//! plus delta stays inside [`JOINT_LIMITS`]; upstream's `curious` and `mock` roll the head further
//! than this robot's ±17°. Body values are offsets from the nominal stance, clamped at load to
//! the ranges below.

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

/// Sounds for one-shot skills: `{"clip_excited": "excited", ...}`, skill name to voice-bank tag,
/// played when the skill starts. Its own file rather than a `robotd.toml` key because every other
/// daemon parses that file strictly, and outside [`EMOTIONS_DIR`] because every `.json` there is
/// read as an emotion.
pub const SKILL_SOUNDS: &str = "/var/lib/robot/skill-sounds.json";

/// The skill sounds in `path`. No file is no sounds; an unknown tag is dropped with a warning.
pub fn skill_sounds(path: &Path) -> BTreeMap<String, &'static str> {
    let text = match std::fs::read_to_string(path) {
        Ok(text) => text,
        Err(e) if e.kind() == std::io::ErrorKind::NotFound => return BTreeMap::new(),
        Err(e) => {
            tracing::warn!(file = %path.display(), error = %e, "skill sounds not read");
            return BTreeMap::new();
        }
    };
    parse_skill_sounds(&text).unwrap_or_else(|e| {
        tracing::warn!(file = %path.display(), error = %e, "skill sounds skipped");
        BTreeMap::new()
    })
}

fn parse_skill_sounds(text: &str) -> Result<BTreeMap<String, &'static str>, String> {
    let raw: BTreeMap<String, String> = serde_json::from_str(text).map_err(|e| e.to_string())?;
    Ok(raw.into_iter().filter_map(|(skill, tag)| {
        let known = SOUND_TAGS.iter().find(|known| **known == tag).copied();
        if known.is_none() {
            tracing::warn!(skill, tag, "skill sound: no such voice-bank tag");
        }
        Some((skill, known?))
    }).collect())
}

#[cfg(test)]
#[test]
fn skill_sounds_keep_known_tags() {
    let sounds = parse_skill_sounds(r#"{"clip_shy": "content", "clip_x": "nope"}"#).unwrap();
    assert_eq!(sounds.get("clip_shy"), Some(&"content"));
    assert_eq!(sounds.len(), 1);
    assert!(parse_skill_sounds("[").is_err());
}

/// Index of `neck_pitch` in the joint arrays; the four head joints follow in the head command's
/// order (neck_pitch, head_pitch, head_yaw, head_roll).
const NECK_INDEX: usize = 5;

/// The policy whose observation's body-pose slots are trained, by the label the controller
/// reports. `walk` ignores them.
pub const BODY_POLICY: &str = "stand";

/// Body-pose ranges the standing policy was checked to follow without falling, in the CPU replay
/// simulator (roll and pitch at 80-95 %, height at about 55 %, up to about 3 Hz). Not yet
/// checked on a robot: these are the knobs to tighten if it wobbles.
pub const BODY_Z_RANGE_M: (f64, f64) = (-0.020, 0.010);
pub const BODY_ROLL_MAX_RAD: f64 = 20.0 * std::f64::consts::PI / 180.0;
pub const BODY_PITCH_MAX_RAD: f64 = 15.0 * std::f64::consts::PI / 180.0;

/// Voice-bank tags a gesture may name. One-shots only: `wheee` is a held ride and `mouth` a
/// playlist, neither of which is a sound to fire once.
const SOUND_TAGS: [&str; 17] = [
    "alarm", "greet", "inquire", "peck", "chirp", "coo",
    "happy", "excited", "content", "curious", "surprised", "sad", "annoyed", "sleepy",
    "babble", "babble_ask", "babble_exclaim",
];

/// One keyframe as the file has it. Fields this player has no use for are ignored.
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(default)]
struct Key {
    t: f64,
    neck: f64,
    head_pitch: f64,
    head_yaw: f64,
    head_roll: f64,
    body_z: f64,
    body_roll: f64,
    body_pitch: f64,
}

/// A head command held to the head joints' travel around `home`, the pose the command is a
/// delta from. At load that is the built-in standing pose; the loop applies it again with the
/// home the loaded policies actually declare, which is the one the angles end up measured from.
pub fn clamp_head(head: [f64; 4], home: &[f64; duck_control::NUM_JOINTS]) -> [f64; 4] {
    std::array::from_fn(|j| {
        let (lower, upper) = JOINT_LIMITS[NECK_INDEX + j];
        head[j].clamp(lower - home[NECK_INDEX + j], upper - home[NECK_INDEX + j])
    })
}

/// What an emotion asks for at one instant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Frame {
    /// Neck pitch, head pitch, head yaw, head roll: the head command's order.
    pub head: [f64; 4],
    /// z, roll, pitch: the body pose's order. Read it through [`Frame::body_under`].
    body: [f64; 3],
}

impl Frame {
    /// The body pose to command while `policy` drives, or `None` when that policy does not
    /// follow one, in which case the body command is left exactly as it was.
    pub fn body_under(&self, policy: &str) -> Option<[f64; 3]> {
        (policy == BODY_POLICY).then_some(self.body)
    }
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
    /// Time and what is asked for then, within the head's joint limits and the body ranges.
    keys: Vec<(f64, Frame)>,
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
            let head = [k.neck, k.head_pitch, k.head_yaw, k.head_roll];
            let body = [k.body_z, k.body_roll, k.body_pitch];
            if !k.t.is_finite() || head.iter().chain(&body).any(|v| !v.is_finite()) {
                return Err(format!("keyframe {i} has a value that is not a number"));
            }
            if i > 0 && k.t <= keys[i - 1].t {
                return Err(format!("keyframe {i} is not after the one before it"));
            }
            let head = clamp_head(head, &DEFAULT_POSITION);
            let body = [
                body[0].clamp(BODY_Z_RANGE_M.0, BODY_Z_RANGE_M.1),
                body[1].clamp(-BODY_ROLL_MAX_RAD, BODY_ROLL_MAX_RAD),
                body[2].clamp(-BODY_PITCH_MAX_RAD, BODY_PITCH_MAX_RAD),
            ];
            out.push((k.t, Frame { head, body }));
        }
        Ok(Self { keys: out, sound })
    }

    pub fn sound(&self) -> Option<&Sound> {
        self.sound.as_ref()
    }

    /// The frame `t` seconds in, interpolated between keyframes, or `None` past the last.
    pub fn frame_at(&self, t: f64) -> Option<Frame> {
        let last = self.keys.last()?;
        if t > last.0 {
            return None;
        }
        let next = self.keys.partition_point(|k| k.0 < t);
        let (a, b) = match next {
            0 => (&self.keys[0], &self.keys[0]),
            i => (&self.keys[i - 1], &self.keys[i]),
        };
        let w = if b.0 > a.0 { ((t - a.0) / (b.0 - a.0)).clamp(0.0, 1.0) } else { 0.0 };
        // This form is exact at both ends, so a keyframe at a limit is played at that limit.
        let lerp = |x: f64, y: f64| x * (1.0 - w) + y * w;
        Some(Frame {
            head: std::array::from_fn(|j| lerp(a.1.head[j], b.1.head[j])),
            body: std::array::from_fn(|j| lerp(a.1.body[j], b.1.body[j])),
        })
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
            Ok((format!("{}_{name}", &stem[..stem.len().min(1)]), emotion))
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

    /// This tick's frame, or `None` once it is over.
    pub fn frame(&self, now: Instant) -> Option<Frame> {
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
        let mid = e.frame_at(0.05).expect("playing").head;
        assert!((mid[1] - 0.2).abs() < 1e-9);
        assert!(mid[2].abs() < 1e-9);
        assert!((e.frame_at(0.025).expect("playing").head[1] - 0.1).abs() < 1e-9);
        assert_eq!(e.frame_at(0.0).expect("first keyframe").head, [0.0, 0.0, 0.2, 0.0]);
        assert_eq!(e.frame_at(0.1).expect("last keyframe").head[1], 0.4);
        assert_eq!(e.frame_at(0.11), None, "over after the last keyframe");
    }

    /// The format is the emotions repo's, which carries fields this player has no use for
    /// (`twist`, `soften`, `relax`, the mouth, the sit). None may refuse a file.
    #[test]
    fn unknown_fields_are_ignored_and_missing_ones_are_zero() {
        let e = emotion(
            r#"{"step_s": 0.1, "keyframes": [{"t": 0.0, "twist": [0, 0, 0], "soften": false,
                 "relax": false, "mouth": 1.0, "skill": "sit", "head_yaw": 0.3}]}"#,
        );
        let f = e.frame_at(0.0).expect("playing");
        assert_eq!(f.head, [0.0, 0.0, 0.3, 0.0]);
        assert_eq!(f.body_under(BODY_POLICY), Some([0.0; 3]));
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
        let head = e.frame_at(0.0).unwrap().head;
        assert_eq!(head[3], JOINT_LIMITS[8].1 - DEFAULT_POSITION[8]);
        assert_eq!(head[0], JOINT_LIMITS[5].1 - DEFAULT_POSITION[5]);
    }

    /// The policies on the robot declare their own standing pose, which is not the built-in
    /// one: the clips' and the standing policy's neck rests 0.062 rad higher. Held to that
    /// home, as the loop does, nothing shipped leaves the head's travel either.
    #[test]
    fn head_angles_stay_within_limits_around_the_policy_home_too() {
        let mut home = DEFAULT_POSITION;
        home[5] = 0.411106855;
        home[6] = 0.349747628;
        let at_limit = clamp_head([JOINT_LIMITS[5].1 - DEFAULT_POSITION[5], 0.0, 0.0, 0.0], &home);
        assert!((home[5] + at_limit[0] - JOINT_LIMITS[5].1).abs() < 1e-12, "not held to the travel");
        let library = Library::load(&shipped());
        for (name, e) in &library.0 {
            let mut t = 0.0;
            while let Some(frame) = e.frame_at(t) {
                for (j, delta) in clamp_head(frame.head, &home).iter().enumerate() {
                    let (lower, upper) = JOINT_LIMITS[NECK_INDEX + j];
                    let angle = home[NECK_INDEX + j] + delta;
                    assert!((lower - 1e-9..=upper + 1e-9).contains(&angle), "{name} at {t:.3}s");
                }
                t += 0.005;
            }
        }
    }

    #[test]
    fn body_channels_load_interpolate_and_clamp() {
        let e = emotion(
            r#"{"keyframes": [{"t": 0.0},
                 {"t": 0.2, "body_z": -0.01, "body_roll": 0.2, "body_pitch": -0.1},
                 {"t": 0.4, "body_z": 0.5, "body_roll": -9.0, "body_pitch": 9.0},
                 {"t": 0.6, "body_z": -0.5}]}"#,
        );
        let body = |t: f64| e.frame_at(t).expect("playing").body_under(BODY_POLICY).unwrap();
        assert_eq!(body(0.0), [0.0; 3]);
        assert_eq!(body(0.2), [-0.01, 0.2, -0.1]);
        for (got, want) in body(0.1).iter().zip([-0.005, 0.1, -0.05]) {
            assert!((got - want).abs() < 1e-12);
        }
        assert_eq!(body(0.4), [BODY_Z_RANGE_M.1, -BODY_ROLL_MAX_RAD, BODY_PITCH_MAX_RAD]);
        assert_eq!(body(0.6)[0], BODY_Z_RANGE_M.0);
        assert!(parse(r#"{"keyframes": [{"t": 0.0, "body_roll": 1e999}]}"#, "x", None).is_err());
    }

    /// The same frame under a policy that does not follow the body pose: the head still plays,
    /// and there is no body command at all, so the loop leaves its own untouched.
    #[test]
    fn the_body_is_commanded_only_under_the_stand_policy() {
        let e = emotion(r#"{"keyframes": [{"t": 0.0, "head_yaw": 0.3, "body_roll": 0.2}]}"#);
        let f = e.frame_at(0.0).expect("playing");
        assert_eq!(f.body_under("stand"), Some([0.0, 0.2, 0.0]));
        for policy in ["walk", "velstand", "sit", "roulade", ""] {
            assert_eq!(f.body_under(policy), None, "{policy}");
            assert_eq!(f.head[2], 0.3);
        }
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
    /// its wav, the 18 gestures of `gestures.json` and the dance of `dances.json`.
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
        wanted.push("d_groove_110");
        wanted.sort();
        assert_eq!(names, wanted);
        for name in emotions {
            let sound = library.get(name).unwrap().sound();
            assert!(matches!(sound, Some(Sound::File(_))), "{name} has no wav");
        }
        assert_eq!(library.get("g_yes").unwrap().sound(), Some(&Sound::Tag("happy")));
        assert_eq!(library.get("g_laugh").unwrap().sound(), Some(&Sound::Tag("excited")));
        let dance = library.get("d_groove_110").unwrap();
        assert_eq!(dance.keys.len(), 259);
        assert!((dance.keys.last().unwrap().0 - 18.155).abs() < 1e-9);
        assert!(dance.keys.iter().any(|(_, f)| f.body[1] != 0.0), "the dance has no body roll");
    }

    /// Played at the control rate and finer, nothing shipped ever asks a head joint for an angle
    /// outside its travel, or the body for a pose outside the checked ranges.
    #[test]
    fn every_commanded_head_angle_stays_within_the_joint_limits() {
        let library = Library::load(&shipped());
        assert_eq!(library.names().count(), 32);
        for (name, e) in &library.0 {
            let end = e.keys.last().unwrap().0;
            assert!(end > 0.0 && e.frame_at(end).is_some(), "{name} does not play");
            let mut t = 0.0;
            while let Some(frame) = e.frame_at(t) {
                let [z, roll, pitch] = frame.body;
                assert!(
                    (BODY_Z_RANGE_M.0 - 1e-12..=BODY_Z_RANGE_M.1 + 1e-12).contains(&z)
                        && roll.abs() <= BODY_ROLL_MAX_RAD + 1e-12
                        && pitch.abs() <= BODY_PITCH_MAX_RAD + 1e-12,
                    "{name} at {t:.3}s: body {:?}",
                    frame.body
                );
                for (j, delta) in frame.head.iter().enumerate() {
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
