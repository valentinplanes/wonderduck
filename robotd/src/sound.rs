//! The robot's voice, at play time: pick a wav from the bank, feed it to `aplay`.
//!
//! Ported from the prototype's `play_voice` / `start_wheee`. The codec PCM is exclusive and
//! single-client, which two properties fall out of:
//!
//!  - **One playing child, and a new sound kills it.** That is what lets someone spam the
//!    chirp trigger cleanly — each press cuts the previous call off — and why everything
//!    that plays goes through this one struct, owned by the control loop.
//!  - **The wheee ride streams into a single `aplay`**: start → loop (repeating while held)
//!    → end, written by a paced thread so the pipe never queues more than ~250 ms — else
//!    the release would land that late. The ride has *two* exits, and they are not the
//!    same: a client that says "released" cuts it (kill the child, the writer exits on the
//!    broken pipe), while a hold that merely went stale lands it — the writer is let out of
//!    its loop and writes the end segment into a pipe that is still open. Only the second
//!    one ever plays `wheee_end_*`, which is why [`Ride`] is a state and not a bool.
//!
//! Playing is spawning: nothing here blocks the 50 Hz tick except the deliberately blocking
//! goodbye peck right before power-off, when there is no tick left to miss — and that one is
//! bounded, because a wedged PCM must not be able to hold up the power-off.

mod clip;
#[cfg(target_os = "linux")]
pub(crate) mod board;

use std::io::Write;
use std::os::unix::process::CommandExt;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::Arc;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use crate::intents::{SoundHold, WheeeHold};
use clip::{Clip, block_sigpipe};

/// How long the blocking goodbye peck may hold up the power-off. The longest bank sound is
/// well under a second; this is a ceiling on a wedged PCM, not a playback budget.
const BLOCKING_PLAY_MAX: Duration = Duration::from_millis(1500);
const MOUTH_PCM_ARGS: [&str; 2] = ["--buffer-time=40000", "--period-time=10000"];
const MOUTH_RAW_ARGS: [&str; 8] = ["-t", "raw", "-f", "S16_LE", "-c", "2", "-r", "48000"];

pub(crate) fn mouth_sound_setting(path: &Path) -> Option<bool> {
    match std::fs::read(path) {
        Ok(bytes) => serde_json::from_slice::<serde_json::Value>(&bytes)
            .ok()?.get("enabled")?.as_bool(),
        Err(error) if error.kind() == std::io::ErrorKind::NotFound => Some(true),
        Err(_) => None,
    }
}

/// What owns the single-client PCM. Not a bool and not two: every one of these is a state that a
/// one-shot, a trigger press and a power-off have to tell apart.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Ride {
    /// No ride. The PCM is free for one-shots.
    Off,
    /// The writer thread is streaming start → loop into an open pipe.
    Riding,
    /// The writer is on the end segment, or `aplay` is draining it. Reaped when the child
    /// exits; a fresh press supersedes it.
    Landing,
    /// A named clip is looping until released or its hold expires.
    Clip,
}

/// The player. Constructed once by the control loop; `None`-like when the bank is missing —
/// every play degrades to a debug line, so a robot without a generated bank (or a codec)
/// walks fine and stays quiet.
pub struct Sound {
    bank: PathBuf,
    clips_dir: PathBuf,
    device: String,
    player: PathBuf,
    child: Option<Child>,
    /// The wheee rider loops while this is true. Shared with the writer thread; clearing
    /// it *without* killing the child is what makes the end segment play.
    wheee_held: Arc<AtomicBool>,
    /// What the ride is doing. Not a bool: a plain sound must not flip it, and "landing"
    /// (the end segment is being written) has to be told apart from both "riding" and
    /// "off", or the trigger restarts a ride that is still finishing.
    ride: Ride,
    /// Bank missing is logged once, not per press.
    warned_missing: bool,
    /// The last bank file played, so the next pick of the same tag is a different variant:
    /// hearing one sound twice in a row is what makes a pet sound like a recording.
    last_pick: Option<PathBuf>,
    clip: Option<Clip>,
    mouth_playlist: Arc<arc_swap::ArcSwap<duck_ipc_proto::mouth_audio::Playlist>>,
    last_mouth_clip: Arc<arc_swap::ArcSwapOption<PathBuf>>,
    mouth_repeat: Option<Arc<AtomicBool>>,
    next_mouth_repeat: Option<Instant>,
    mouth_enabled: bool,
    mouth_playing: bool,
}

impl Sound {
    pub fn new(bank: PathBuf, device: String, player: PathBuf) -> Self {
        Self {
            bank,
            clips_dir: PathBuf::from(duck_ipc_proto::SOUND_CLIPS_DIR),
            device,
            player,
            child: None,
            wheee_held: Arc::new(AtomicBool::new(false)),
            ride: Ride::Off,
            warned_missing: false,
            last_pick: None,
            clip: None,
            mouth_playlist: Arc::new(arc_swap::ArcSwap::from_pointee(duck_ipc_proto::mouth_audio::Playlist {
                settings: duck_ipc_proto::mouth_audio::Settings::default(),
                tracks: Vec::new(),
            })),
            last_mouth_clip: Arc::new(arc_swap::ArcSwapOption::empty()),
            mouth_repeat: None,
            next_mouth_repeat: None,
            mouth_enabled: true,
            mouth_playing: false,
        }
    }

    fn player_command(&self) -> Command {
        let mut command = Command::new(&self.player);
        // The board adapter may own a playback child. Stop the whole group so neither the
        // PCM nor amplifier GPIO outlives its sound; give the adapter time to drive GPIO low.
        command.process_group(0);
        command
    }

    /// Random wav from the bank's `tag` directory — the prototype's nanos-based pick, which
    /// is exactly as random as a duck needs.
    fn pick(&mut self, tag: &str) -> Option<PathBuf> {
        let dir = self.bank.join(tag);
        let mut files: Vec<_> = std::fs::read_dir(&dir)
            .ok()?
            .filter_map(|e| Some(e.ok()?.path()))
            .filter(|p| p.extension().is_some_and(|x| x == "wav"))
            .collect();
        if files.is_empty() {
            return None;
        }
        files.sort();
        if files.len() > 1 {
            files.retain(|f| Some(f) != self.last_pick.as_ref());
        }
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.subsec_nanos() as usize)
            .unwrap_or(0);
        let pick = files.swap_remove(nanos % files.len());
        self.last_pick = Some(pick.clone());
        Some(pick)
    }

    /// Stop whatever is on the PCM, now. The ride's abrupt exit, and what every one-shot
    /// does to its predecessor.
    fn stop_child(&mut self) {
        self.mouth_playing = false;
        if let Some(repeat) = self.mouth_repeat.take() {
            repeat.store(false, Ordering::Relaxed);
        }
        self.wheee_held.store(false, Ordering::Relaxed);
        self.ride = Ride::Off;
        if let Some(clip) = self.clip.take() {
            clip.cancel.store(true, Ordering::Relaxed);
        }
        if let Some(mut child) = self.child.take()
            && let Ok(None) = child.try_wait()
        {
            signal_player(&child, libc::SIGTERM);
            // GPIO cleanup and child reaping run outside the control tick.
            std::thread::spawn(move || wait_bounded(&mut child, Duration::from_millis(500)));
        }
    }

    /// The ride's *other* exit: let the writer out of its loop but leave the pipe open, so
    /// it writes the end segment and `aplay` drains it. The child stays parented here and
    /// is reaped by [`Self::reap_landing`] on a later tick.
    fn land_ride(&mut self) {
        self.wheee_held.store(false, Ordering::Relaxed);
        self.ride = Ride::Landing;
        if self.child.is_none() {
            // Nothing to land (the degraded path's one-shot already finished, or never
            // spawned): the PCM is free again straight away.
            self.ride = Ride::Off;
        }
    }

    /// Free the PCM once a landing ride has actually finished. Called per tick while
    /// landing, which is the only cadence available — nothing here waits.
    fn reap_landing(&mut self) {
        match self.child.as_mut().map(|c| c.try_wait()) {
            None | Some(Ok(Some(_))) | Some(Err(_)) => {
                self.child = None;
                self.ride = Ride::Off;
            }
            Some(Ok(None)) => {}
        }
    }

    /// Play a voice-bank sound, cutting off any still-playing one. `blocking` waits for
    /// playback — used right before poweroff so the goodbye peck is heard.
    pub fn play(&mut self, tag: &str, blocking: bool) {
        if tag == "mouth" {
            if self.mouth_enabled && self.ride == Ride::Off {
                self.play_mouth_clip(false);
            }
            return;
        }
        // A ride owns the single-client PCM for as long as it lasts. Cutting it for a
        // 200 ms chirp would restart the wheee from its start segment on every press of the
        // other trigger — and holding both triggers is the expected way to use them, since
        // either one opens the mouth. The one-shot is dropped, not queued: it is an event,
        // and an event that arrives during a ride is stale by the time the ride ends.
        //
        // The blocking goodbye peck is the exception, and the only one: it is the last
        // sound this process makes, so it takes the PCM off whatever holds it.
        if self.ride != Ride::Off && !blocking {
            tracing::debug!(tag, "sound skipped: the wheee ride has the PCM");
            return;
        }
        self.stop_child();
        let Some(wav) = self.pick(tag) else {
            if !self.warned_missing {
                self.warned_missing = true;
                tracing::warn!(
                    bank = %self.bank.display(),
                    "no voice bank — sounds are skipped (run `sounds ensure-bank`)"
                );
            }
            return;
        };
        self.spawn(&wav, blocking);
    }

    /// Play one wav file the way [`Self::play`] plays a bank sound: an emotion's own sound,
    /// which is a file beside its keyframes rather than a tag in the bank.
    pub fn play_file(&mut self, wav: &Path) {
        if self.ride != Ride::Off {
            tracing::debug!(wav = %wav.display(), "sound skipped: a held sound has the PCM");
            return;
        }
        self.stop_child();
        self.spawn(wav, false);
    }

    /// Cut a one-shot short: an emotion's sound when the emotion is. Never a ride, a clip or a
    /// mouth sound, which hold the PCM for reasons of their own.
    pub fn stop(&mut self) {
        if self.ride == Ride::Off && !self.mouth_playing {
            self.stop_child();
        }
    }

    fn spawn(&mut self, wav: &Path, blocking: bool) {
        let child = self
            .player_command()
            .args(["-q", "-D", &self.device])
            .arg(wav)
            .stdin(Stdio::null())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn();
        match child {
            Ok(mut c) if blocking => wait_bounded(&mut c, BLOCKING_PLAY_MAX),
            Ok(c) => self.child = Some(c),
            Err(e) => tracing::warn!(error = %e, wav = %wav.display(), "audio player failed"),
        }
    }

    pub fn update_hold(&mut self, hold: SoundHold) {
        match hold {
            SoundHold::Wheee(hold) => {
                self.release_clip();
                self.wheee(hold);
            }
            SoundHold::Clip(name) => self.hold_clip(name),
        }
    }

    pub fn repeat_mouth_if_idle(&mut self, held: bool, now: Instant) {
        // Collect a finished one-shot player now rather than when the next sound plays: it
        // already drove the amplifier enable low on its way out, but a robot that stays quiet
        // kept it as a zombie for as long as it stayed quiet. A ride's child is reaped by its
        // own landing path.
        if self.ride == Ride::Off && self.child.as_mut().is_some_and(|child| !matches!(child.try_wait(), Ok(None))) {
            self.child = None;
        }
        if !held || !self.mouth_enabled {
            if let Some(repeat) = self.mouth_repeat.take() {
                repeat.store(false, Ordering::Relaxed);
            }
            self.next_mouth_repeat = None;
            return;
        }
        if self.ride != Ride::Off
            || self.next_mouth_repeat.is_some_and(|next| now < next)
            || self.child.as_mut().is_some_and(|child| !matches!(child.try_wait(), Ok(Some(_))))
        {
            return;
        }
        // Bound retries if the audio player exits immediately or fails to start.
        self.next_mouth_repeat = Some(now + Duration::from_millis(150));
        self.play_mouth_clip(true);
    }

    pub fn set_mouth_enabled(&mut self, enabled: bool) {
        self.mouth_enabled = enabled;
        if !enabled && self.mouth_playing {
            self.stop_child();
        }
    }

    pub fn set_mouth_playlist(&mut self, playlist: Arc<duck_ipc_proto::mouth_audio::Playlist>) {
        if !Arc::ptr_eq(&self.mouth_playlist.load(), &playlist) {
            self.mouth_playlist.store(playlist);
        }
    }

    fn play_mouth_clip(&mut self, repeat: bool) {
        let Some(clip) = pick_mouth_clip(&self.mouth_playlist.load(), self.last_mouth_clip.load().as_deref()) else {
            return;
        };
        self.stop_child();
        let source = if repeat { Path::new("-") } else { &clip };
        // Explicit ALSA buffering bypasses the board player's announcement pre-roll.
        let mut player = self.player_command();
        player.args(["-q", "-D", &self.device]).args(MOUTH_PCM_ARGS);
        if repeat {
            player.args(MOUTH_RAW_ARGS);
        }
        player.arg(source);
        #[cfg(target_os = "linux")]
        if self.player.file_name().is_some_and(|name| name == "audio-output.py")
            && board::speaker_device(&self.device)
            && let Ok(executable) = std::env::current_exe()
        {
            player = Command::new(executable);
            player.process_group(0).arg(board::PLAYER_FLAG).arg(&self.device).arg(source);
        }
        let child = player
            .stdin(if repeat { Stdio::piped() } else { Stdio::null() })
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn();
        match child {
            Ok(mut child) => {
                self.last_mouth_clip.store(Some(Arc::new(clip.clone())));
                if let Some(stdin) = child.stdin.take() {
                    let held = Arc::new(AtomicBool::new(true));
                    let repeat_held = Arc::clone(&held);
                    let last_clip = Arc::clone(&self.last_mouth_clip);
                    let playlist = Arc::clone(&self.mouth_playlist);
                    let first = clip.clone();
                    if std::thread::Builder::new().name("mouth-audio".into()).spawn(move || {
                        stream_mouth(stdin, repeat_held, last_clip, playlist, first);
                    }).is_ok() {
                        self.mouth_repeat = Some(held);
                    }
                }
                self.mouth_playing = true;
                self.child = Some(child);
                tracing::debug!(clip = %clip.display(), repeat, "mouth sound");
            }
            Err(error) => tracing::warn!(%error, clip = %clip.display(), "cannot start mouth sound"),
        }
    }

    /// The ride, level-driven: the loop calls this every tick with what the wheee hold
    /// currently says. The rising edge starts it; the two ways of stopping are different
    /// sounds, which is the whole point of [`WheeeHold`] carrying three states.
    pub fn wheee(&mut self, hold: WheeeHold) {
        if self.ride == Ride::Clip {
            return;
        }
        match hold {
            // A press during a landing ride supersedes it — `start_wheee` takes the PCM.
            WheeeHold::Held if self.ride != Ride::Riding => self.start_wheee(),
            WheeeHold::Held => {}
            // The client said "released": cut it, as the prototype does.
            WheeeHold::Released if self.ride != Ride::Off => self.stop_child(),
            // The hold went stale — the client stopped re-notifying, or stopped existing.
            // Land the ride rather than chopping it: nobody asked for a cut.
            WheeeHold::Decayed if self.ride == Ride::Riding => self.land_ride(),
            WheeeHold::Decayed if self.ride == Ride::Landing => self.reap_landing(),
            WheeeHold::Released | WheeeHold::Decayed => {}
        }
    }

    /// A bank with no wheee triads — a half-rendered `ensure-bank`, or a bank from before
    /// the wheee was segmented. Fall back to the plain one-shot, and *latch the ride
    /// anyway*: the trigger asks every 20 ms, and without a latch this path would fork,
    /// exec and kill `aplay` fifty times a second (plus a `read_dir` and three ~110 KB
    /// reads per tick) for as long as the trigger is down, with nothing audible to show
    /// for it. Landing it is a no-op — there is no end segment to write.
    fn degraded_wheee(&mut self) {
        self.play("wheee", false);
        self.ride = Ride::Riding;
    }

    /// Stream start → loop (while held) → end into one `aplay`, so the loop wraps gap-free.
    fn start_wheee(&mut self) {
        self.stop_child();
        let dir = self.bank.join("wheee");
        let mut letters: Vec<String> = std::fs::read_dir(&dir)
            .map(|rd| {
                rd.filter_map(|e| {
                    let name = e.ok()?.file_name().into_string().ok()?;
                    Some(
                        name.strip_prefix("wheee_start_")?
                            .strip_suffix(".wav")?
                            .to_owned(),
                    )
                })
                .collect()
            })
            .unwrap_or_default();
        if letters.is_empty() {
            // A bank without triads (or no bank): the one-shot path says what's wrong.
            self.degraded_wheee();
            return;
        }
        letters.sort();
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.subsec_nanos() as usize)
            .unwrap_or(0);
        let letter = letters.swap_remove(nanos % letters.len());
        let seg = |name: &str| read_wav_pcm(&dir.join(format!("wheee_{name}_{letter}.wav")));
        let (Some((rate, start_pcm)), Some((_, loop_pcm)), Some((_, end_pcm))) =
            (seg("start"), seg("loop"), seg("end"))
        else {
            self.degraded_wheee();
            return;
        };
        let child = self
            .player_command()
            .args([
                "-q",
                "-D",
                &self.device,
                "-t",
                "raw",
                "-f",
                "S16_LE",
                "-c",
                "1",
            ])
            .args(["-r", &rate.to_string(), "--buffer-time=120000"])
            .stdin(Stdio::piped())
            .stdout(Stdio::null())
            .stderr(Stdio::inherit())
            .spawn();
        let Ok(mut child) = child else {
            tracing::debug!("aplay failed; no wheee");
            return;
        };
        let Some(mut stdin) = child.stdin.take() else {
            return;
        };
        self.child = Some(child);
        self.ride = Ride::Riding;
        self.wheee_held.store(true, Ordering::Relaxed);
        let held = self.wheee_held.clone();

        std::thread::Builder::new()
            .name("wheee".into())
            .spawn(move || {
                use std::io::Write;
                // robotd restores SIGPIPE's default disposition at startup (so piping its
                // stdout behaves), which would make a write into a dead aplay kill the
                // whole daemon. Block it on this thread — the writes then fail with EPIPE,
                // which every `send` below already treats as "the ride is over".
                unsafe {
                    let mut set: libc::sigset_t = std::mem::zeroed();
                    libc::sigemptyset(&mut set);
                    libc::sigaddset(&mut set, libc::SIGPIPE);
                    libc::pthread_sigmask(libc::SIG_BLOCK, &set, std::ptr::null_mut());
                }
                // Pace writes to stay only ~250 ms ahead of playback — otherwise the pipe
                // queues ~0.7 s of loop audio and the end starts that late after release.
                const CHUNK: usize = 8192;
                let bytes_per_sec = f64::from(rate) * 2.0;
                let t0 = Instant::now();
                let mut sent = 0usize;
                let mut send = |stdin: &mut std::process::ChildStdin, chunk: &[u8]| -> bool {
                    let ahead = sent as f64 / bytes_per_sec - t0.elapsed().as_secs_f64();
                    if ahead > 0.25 {
                        std::thread::sleep(Duration::from_secs_f64(ahead - 0.25));
                    }
                    sent += chunk.len();
                    stdin.write_all(chunk).is_ok()
                };
                for chunk in start_pcm.chunks(CHUNK) {
                    if !send(&mut stdin, chunk) {
                        return;
                    }
                }
                'ride: while held.load(Ordering::Relaxed) {
                    for chunk in loop_pcm.chunks(CHUNK) {
                        if !send(&mut stdin, chunk) {
                            break 'ride;
                        }
                    }
                }
                // Out of the loop with the pipe still open: the hold decayed and
                // `land_ride` cleared the flag without killing us. Play the ride out.
                for chunk in end_pcm.chunks(CHUNK) {
                    if !send(&mut stdin, chunk) {
                        return;
                    }
                }
            })
            .ok();
    }
}

impl Drop for Sound {
    fn drop(&mut self) {
        self.stop_child();
    }
}

fn pick_mouth_clip(playlist: &duck_ipc_proto::mouth_audio::Playlist, previous: Option<&PathBuf>) -> Option<PathBuf> {
    if !playlist.settings.random {
        return playlist.tracks.iter().find(|track| track.id == playlist.settings.selected)
            .map(|track| track.path.clone());
    }
    let previous = previous.filter(|_| playlist.tracks.len() > 1);
    let mut tracks = playlist.tracks.iter().filter(|track| Some(&track.path) != previous);
    let choices = tracks.clone().count();
    if choices == 0 {
        return None;
    }
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map_or(0, |time| time.subsec_nanos() as usize);
    tracks.nth(nanos % choices).map(|track| track.path.clone())
}

fn read_mouth_clip(clip: &Path) -> Option<Vec<u8>> {
    let mut wav = hound::WavReader::open(clip).ok()?;
    let spec = wav.spec();
    if spec.channels != 2 || spec.sample_rate != 48_000
        || spec.bits_per_sample != 16 || spec.sample_format != hound::SampleFormat::Int
    {
        return None;
    }
    let samples = wav.samples::<i16>().collect::<Result<Vec<_>, _>>().ok()?;
    let frames = samples.chunks_exact(2);
    let audible = |frame: &[i16]| frame.iter().any(|sample| sample.unsigned_abs() >= 328);
    // Retain 5 ms at either edge of the audible samples so the clip keeps its fade.
    let frame_count = frames.len();
    let first = frames.clone().position(audible).unwrap_or(0).saturating_sub(240);
    let end = frames.rev().position(audible)
        .map_or(frame_count, |trailing| (frame_count - trailing + 240).min(frame_count));
    Some(samples[first * 2..end * 2].iter().flat_map(|sample| sample.to_le_bytes()).collect())
}

fn stream_mouth(
    mut sink: impl Write,
    held: Arc<AtomicBool>,
    last_clip: Arc<arc_swap::ArcSwapOption<PathBuf>>,
    playlist: Arc<arc_swap::ArcSwap<duck_ipc_proto::mouth_audio::Playlist>>,
    first_clip: PathBuf,
) {
    block_sigpipe();
    let mut clip = first_clip;
    while held.load(Ordering::Relaxed) {
        let Some(pcm) = read_mouth_clip(&clip) else {
            tracing::warn!(clip = %clip.display(), "cannot read mouth clip");
            return;
        };
        last_clip.store(Some(Arc::new(clip.clone())));
        for chunk in pcm.chunks(1920) {
            if !held.load(Ordering::Relaxed) || sink.write_all(chunk).is_err() {
                return;
            }
        }
        let Some(next) = pick_mouth_clip(&playlist.load(), Some(&clip)) else { return };
        clip = next;
    }
}

fn signal_player(child: &Child, signal: i32) {
    // SAFETY: this child was spawned in its own process group, whose ID is the child's PID.
    let result = unsafe { libc::kill(-(child.id() as libc::pid_t), signal) };
    if result != 0 && std::io::Error::last_os_error().raw_os_error() != Some(libc::ESRCH) {
        tracing::warn!(error = %std::io::Error::last_os_error(), "cannot stop audio player group");
    }
}

/// Wait for a child, but not forever. The goodbye peck runs with `poweroff()` on the next
/// line: if the PCM wedges — it is single-client, and the ride this just killed does not
/// release the device synchronously — an unbounded `wait()` leaves the robot powered on with
/// its intents already disabled, which is worse than a clipped goodbye.
fn wait_bounded(child: &mut Child, timeout: Duration) {
    let deadline = Instant::now() + timeout;
    loop {
        match child.try_wait() {
            Ok(Some(status)) => {
                if !status.success() {
                    tracing::debug!(%status, "audio player exited");
                }
                return;
            }
            Err(error) => {
                tracing::warn!(%error, "cannot reap audio player");
                return;
            }
            Ok(None) if Instant::now() >= deadline => break,
            Ok(None) => std::thread::sleep(Duration::from_millis(20)),
        }
    }
    tracing::warn!(
        ?timeout,
        "aplay did not finish in time; going on without it"
    );
    signal_player(child, libc::SIGKILL);
    let _ = child.wait();
}

/// Read a PCM wav: (sample_rate, raw S16LE payload). A minimal RIFF chunk walk — enough for
/// the mono 16-bit files the voice bank contains.
fn read_wav_pcm(path: &Path) -> Option<(u32, Vec<u8>)> {
    let b = std::fs::read(path).ok()?;
    if b.len() < 12 || &b[..4] != b"RIFF" || &b[8..12] != b"WAVE" {
        return None;
    }
    let mut rate = 0u32;
    let mut pos = 12usize;
    while pos + 8 <= b.len() {
        let sz = u32::from_le_bytes(b[pos + 4..pos + 8].try_into().ok()?) as usize;
        let body = pos + 8;
        match &b[pos..pos + 4] {
            b"fmt " if body + 8 <= b.len() => {
                rate = u32::from_le_bytes(b[body + 4..body + 8].try_into().ok()?);
            }
            b"data" if rate > 0 => {
                return Some((rate, b[body..(body + sz).min(b.len())].to_vec()));
            }
            _ => {}
        }
        pos = body + sz + (sz & 1);
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pick_never_repeats_the_last_variant() {
        let bank = std::env::temp_dir().join(format!("robotd-pick-{}", std::process::id()));
        std::fs::create_dir_all(bank.join("happy")).unwrap();
        for name in ["happy_a.wav", "happy_b.wav"] {
            std::fs::write(bank.join("happy").join(name), b"").unwrap();
        }
        let mut sound = Sound::new(bank.clone(), "null".into(), "aplay".into());
        let mut last = sound.pick("happy").unwrap();
        for _ in 0..20 {
            let next = sound.pick("happy").unwrap();
            assert_ne!(next, last);
            last = next;
        }
        std::fs::remove_dir_all(bank).unwrap();
    }
}
