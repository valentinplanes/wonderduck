//! Read head feedback on its own connection so it cannot stall the gamepad loop.

use std::io::{self, BufRead, BufReader, Read};
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex, Weak};
use std::time::{Duration, Instant};

use duck_control::hx::encode_position;
use duck_control::manual_head::{FEEDBACK_TTL, measured_position};
use duck_ipc_proto as proto;

/// When, the head's [pitch, yaw] counts, and the trunk orientation (IMU quaternion) if known.
type Sample = Option<(Instant, [u16; 2], Option<[f64; 4]>)>;

pub struct HeadFeedback(Arc<Mutex<Sample>>);

impl HeadFeedback {
    pub fn start(socket: PathBuf) -> Self {
        let latest = Arc::new(Mutex::new(None));
        let reader = Arc::downgrade(&latest);
        if let Err(error) = std::thread::Builder::new()
            .name("pad-head-feedback".into())
            .spawn(move || {
                while reader.strong_count() > 0 {
                    if let Err(error) = subscribe(&socket, &reader) {
                        tracing::debug!(%error, "head feedback interrupted");
                    }
                    if let Some(latest) = reader.upgrade() {
                        *latest.lock().expect("head feedback lock") = None;
                    }
                    std::thread::sleep(Duration::from_millis(250));
                }
            })
        {
            tracing::warn!(%error, "could not start head feedback reader");
        }
        Self(latest)
    }

    pub fn position(&self, now: Instant) -> Option<[u16; 2]> {
        let (at, position, _) = (*self.0.lock().expect("head feedback lock"))?;
        (now.saturating_duration_since(at) <= FEEDBACK_TTL).then_some(position)
    }

    /// The trunk's orientation from the same sample, `[w, x, y, z]`, if fresh.
    pub fn body_quat(&self, now: Instant) -> Option<[f64; 4]> {
        let (at, _, quat) = (*self.0.lock().expect("head feedback lock"))?;
        (now.saturating_duration_since(at) <= FEEDBACK_TTL).then_some(quat).flatten()
    }
}

fn subscribe(socket: &Path, latest: &Weak<Mutex<Sample>>) -> io::Result<()> {
    let mut stream = crate::connection::connect(socket)?;
    let response = crate::connection::exchange(
        &mut stream,
        &proto::Request::call(
            proto::Id::Number(1),
            &proto::Call::RobotSubscribe(proto::SubscribeParams {
                hz: Some(20),
                devices: false,
            }),
        ),
    )?;
    if !response.result_as::<proto::SubscribeResult>()?.accepted {
        return Err(io::Error::other(
            "robotd refused head feedback subscription",
        ));
    }
    stream.set_read_timeout(Some(FEEDBACK_TTL))?;

    let mut reader = BufReader::new(stream);
    let mut line = String::new();
    while latest.strong_count() > 0 {
        line.clear();
        (&mut reader).take(1024 * 1024).read_line(&mut line)?;
        if !line.ends_with('\n') {
            return Err(io::Error::new(
                io::ErrorKind::UnexpectedEof,
                "incomplete robot state",
            ));
        }
        let Some(state) = serde_json::from_str::<proto::Request>(&line)
            .ok()
            .and_then(|request| request.as_state())
        else {
            continue;
        };
        let position = (!state.safety.limp
            && !state.safety.fallen
            && matches!(state.policy.as_str(), "walk" | "stand" | "velstand"))
        .then(|| commanded_position(&state).or_else(|| measured_position(&state)))
        .flatten();
        let quat = state.imu.as_ref().map(|imu| imu.quat);
        if let Some(latest) = latest.upgrade() {
            *latest.lock().expect("head feedback lock") =
                position.map(|position| (Instant::now(), position, quat));
        }
    }
    Ok(())
}

/// The head's commanded [pitch, yaw] counts. Head moves build on this, not on the measured
/// position: the neck sags under gravity (~0.07 rad on pitch), so re-commanding where the head
/// *is* every tick ratchets it down toward the floor.
fn commanded_position(state: &proto::RobotState) -> Option<[u16; 2]> {
    let target = |joint: usize| encode_position(joint, *state.targets.get(joint)?).ok();
    Some([target(6)?, target(7)?])
}
