//! On-demand JPEG and H.264 frames sent to a caller-selected anonymous WebSocket receiver.

use std::sync::Arc;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::Duration;

use futures_util::{SinkExt as _, StreamExt as _};
#[cfg(any(target_os = "linux", feature = "gstreamer"))]
use image::ImageEncoder as _;

/// What the frames are, on the wire.
///
/// The hello carries this, so a receiver branches on it rather than sniffing bytes — and so that
/// adding the second one was a field rather than a protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Encoding {
    /// One JPEG per message, every one independently decodable.
    Jpeg,
    /// H.264 access units, SPS/PPS in front of every keyframe.
    ///
    /// **Cheaper on the board and on the wire, and not free.** The encode is the VPU's rather than
    /// the CPU's and inter-frame prediction is worth five to fifteen times the bytes — but a
    /// receiver joining mid-stream can decode nothing until a keyframe arrives, and a dropped
    /// frame corrupts every frame after it until the next one. Both of those are handled here
    /// rather than wished away: see [`Streamer::start`]'s drop policy and
    /// `pipeline::force_keyframe`.
    #[default]
    H264,
}

impl Encoding {
    pub fn wire_name(self) -> &'static str {
        match self {
            Self::Jpeg => "jpeg",
            Self::H264 => "h264",
        }
    }

    pub fn parse(name: &str) -> Option<Self> {
        match name.to_ascii_lowercase().as_str() {
            "jpeg" | "jpg" | "mjpeg" => Some(Self::Jpeg),
            "h264" | "avc" => Some(Self::H264),
            _ => None,
        }
    }
}

/// One encoded thing to send: a JPEG, or an H.264 access unit.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Unit {
    pub bytes: Vec<u8>,
    /// Whether a receiver could start decoding here. Always true for JPEG; true for an H.264 IDR.
    ///
    /// **This is what makes the drop policy correct.** Discarding the oldest and keeping the
    /// newest is right for independent frames and wrong for a predicted stream: the newest P-frame
    /// refers to one that was thrown away, so a receiver decodes garbage until the next keyframe.
    /// Knowing which is which is the difference between dropping a frame and corrupting a second.
    pub keyframe: bool,
}

/// What to send, and where.
#[derive(Debug, Clone, PartialEq)]
pub struct Config {
    /// `wss://…` for anything that is not on this network. `ws://` is accepted because a laptop
    /// on the bench serving a receiver over TLS is a certificate nobody wants to make, and it is
    /// logged either way — the destination of this robot's camera is worth a line in the journal.
    pub url: String,
    /// Frames a second. Not the capture rate: every frame costs a colour conversion and a JPEG on
    /// the CPU, and what receives them is a model that does not want thirty.
    pub fps: f64,
    /// The longest side, in pixels. Downscale only.
    pub longest: u32,
    /// JPEG quality, 1..=100. Ignored for H.264, whose bitrate is the pipeline's.
    pub quality: u8,
    pub encoding: Encoding,
}

impl Config {
    /// What a caller gets for asking for nothing: enough for a model, cheap enough to ignore.
    pub const DEFAULT_FPS: f64 = 5.0;
    pub const DEFAULT_LONGEST: u32 = 640;
    pub const DEFAULT_QUALITY: u8 = 70;

    /// How long to wait between pulls, which is nothing when the source paces itself.
    ///
    /// A JPEG is made on demand from whatever the camera last captured, so the rate is this
    /// thread's to keep. An H.264 unit arrives when the encoder emits one, and the rate was
    /// already imposed by a `videorate` in the pipeline — so waiting here would delay a frame
    /// that exists rather than avoid making one.
    pub fn interval(&self) -> Duration {
        if self.encoding == Encoding::H264 {
            return Duration::ZERO;
        }
        let fps = if self.fps.is_finite() {
            self.fps
        } else {
            Self::DEFAULT_FPS
        };
        Duration::from_secs_f64(1.0 / fps.clamp(0.2, 15.0))
    }
}

/// What a stream has done so far, for `media.stream`'s answer.
#[derive(Debug, Default)]
pub struct Counters {
    pub connected: AtomicBool,
    /// Frames handed to the socket.
    pub sent: AtomicU64,
    /// Frames encoded and thrown away because the socket was not keeping up.
    ///
    /// **Dropping is correct, and what to drop depends on the encoding.** For JPEG the newest
    /// frame is what a model wants, so the oldest goes. For H.264 a gap corrupts everything until
    /// the next keyframe, so the stream is abandoned to the next one instead — which is why this
    /// can jump by a whole group of pictures at a time.
    pub dropped: AtomicU64,
    /// Text frames the far end sent back — a model's answers, if it sends any.
    pub replies: AtomicU64,
    pub reconnects: AtomicU64,
}

/// How long to wait before redialling, and how much of itself to add as jitter.
///
/// A struct rather than constants because each failure worth
/// testing here is a timing failure, and a test that waited two real seconds per reconnect would
/// be a test nobody runs. `tokio`'s paused clock would do it too, at the cost of a feature on the
/// dependency for the whole crate.
#[derive(Debug, Clone, Copy)]
pub struct Timings {
    pub backoff_start: Duration,
    pub backoff_max: Duration,
    pub jitter: f64,
    pub io_timeout: Duration,
}

impl Default for Timings {
    fn default() -> Self {
        Self {
            backoff_start: Duration::from_secs(2),
            backoff_max: Duration::from_secs(30),
            jitter: 0.2,
            io_timeout: Duration::from_secs(10),
        }
    }
}

/// Dial `url`, send `hello`, then forward every frame until told to stop.
///
/// Reconnects while the stream is enabled. Frames encoded during a disconnect count towards
/// [`Counters::dropped`].
pub async fn pump(
    url: String,
    hello: String,
    mut frames: tokio::sync::mpsc::Receiver<Unit>,
    counters: Arc<Counters>,
    running: Arc<AtomicBool>,
    timings: Timings,
) {
    let mut backoff = timings.backoff_start;
    while running.load(Ordering::Relaxed) {
        match tokio::time::timeout(timings.io_timeout, connect(&url)).await {
            Err(_) => tracing::warn!(%url, "frame receiver handshake timed out"),
            Ok(Err(why)) => {
                counters.connected.store(false, Ordering::Relaxed);
                tracing::warn!(%url, %why, "the frame receiver could not be reached");
            }
            Ok(Ok(mut socket)) => {
                if !running.load(Ordering::Acquire) {
                    break;
                }
                counters.connected.store(true, Ordering::Relaxed);
                backoff = timings.backoff_start;
                tracing::info!(%url, "streaming frames to a receiver this robot dialled");

                let outcome = carry(
                    &mut socket,
                    &hello,
                    &mut frames,
                    &counters,
                    &running,
                    timings.io_timeout,
                )
                .await;
                counters.connected.store(false, Ordering::Relaxed);
                // Closed politely, so the far end knows this was not a crash.
                let _ = tokio::time::timeout(timings.io_timeout, socket.close(None)).await;
                match outcome {
                    Carried::Stopped => break,
                    Carried::Lost(why) => tracing::info!(%url, %why, "the frame stream dropped"),
                }
            }
        }
        if !running.load(Ordering::Relaxed) {
            break;
        }
        counters.reconnects.fetch_add(1, Ordering::Relaxed);
        tokio::time::sleep(jittered(backoff, timings.jitter)).await;
        backoff = (backoff * 2).min(timings.backoff_max);
    }
    counters.connected.store(false, Ordering::Relaxed);
    tracing::info!(%url, "the frame stream ended");
}

type Socket =
    tokio_tungstenite::WebSocketStream<tokio_tungstenite::MaybeTlsStream<tokio::net::TcpStream>>;

/// Why [`carry`] returned, which decides whether to redial.
enum Carried {
    /// Asked to stop. Nothing to redial.
    Stopped,
    Lost(String),
}

async fn connect(url: &str) -> tokio_tungstenite::tungstenite::Result<Socket> {
    let (socket, _) = tokio_tungstenite::connect_async(url).await?;
    Ok(socket)
}

async fn carry(
    socket: &mut Socket,
    hello: &str,
    frames: &mut tokio::sync::mpsc::Receiver<Unit>,
    counters: &Counters,
    running: &AtomicBool,
    io_timeout: Duration,
) -> Carried {
    use tokio_tungstenite::tungstenite::Message;

    // **What is coming, before any of it arrives.** A receiver reading binary frames has no way to
    // know their size, their rate or which robot's camera they are, and guessing from the first
    // JPEG is a decoder's job rather than a protocol.
    if let Err(e) = send(socket, Message::Text(hello.into()), io_timeout).await {
        return Carried::Lost(format!("the hello would not send: {e}"));
    }

    let mut awaiting_key = true;
    loop {
        tokio::select! {
            frame = frames.recv() => match frame {
                None => return Carried::Stopped,
                Some(frame) => {
                    if !running.load(Ordering::Relaxed) {
                        return Carried::Stopped;
                    }
                    if awaiting_key && !frame.keyframe {
                        counters.dropped.fetch_add(1, Ordering::Relaxed);
                        continue;
                    }
                    awaiting_key = false;
                    if let Err(e) = send(socket, Message::Binary(frame.bytes.into()), io_timeout).await {
                        return Carried::Lost(format!("a frame would not send: {e}"));
                    }
                    counters.sent.fetch_add(1, Ordering::Relaxed);
                }
            },
            // **Read, or the connection dies of politeness.** tungstenite answers pings while the
            // stream is polled and not otherwise, so a sender that only ever writes stops
            // answering keepalives and the far end hangs up. Whatever the receiver says back — a
            // model's answer — is counted and logged rather than acted on: nothing on this robot
            // has asked to be driven by it.
            inbound = socket.next() => match inbound {
                None => return Carried::Lost("the receiver closed the socket".to_owned()),
                Some(Err(e)) => return Carried::Lost(e.to_string()),
                Some(Ok(Message::Close(_))) => {
                    return Carried::Lost("the receiver said goodbye".to_owned());
                }
                Some(Ok(Message::Text(text))) => {
                    counters.replies.fetch_add(1, Ordering::Relaxed);
                    tracing::debug!(reply = %text.chars().take(200).collect::<String>(),
                        "the frame receiver answered");
                }
                Some(Ok(_)) => {}
            },
        }
    }
}

async fn send<S>(
    socket: &mut tokio_tungstenite::WebSocketStream<S>,
    message: tokio_tungstenite::tungstenite::Message,
    timeout: Duration,
) -> Result<(), String>
where
    S: tokio::io::AsyncRead + tokio::io::AsyncWrite + Unpin,
{
    tokio::time::timeout(timeout, socket.send(message))
        .await
        .map_err(|_| "write timed out".to_owned())?
        .map_err(|e| e.to_string())
}

fn jittered(base: Duration, jitter: f64) -> Duration {
    base + base.mul_f64(jitter).mul_f64(rand::random::<f64>())
}

/// One encoded frame, on demand, at the size and quality asked for.
///
/// A closure rather than a `Frames` handle, and that is what keeps this module portable:
/// everything that touches GStreamer lives on the far side of it, and the linux-only half is
/// [`jpeg_encoder`] alone. On a laptop a test supplies a closure that returns bytes.
pub type Encode = Arc<dyn Fn(&Config) -> Option<Unit> + Send + Sync>;

/// The H.264 branch's caps and frame rate limit.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct H264Format {
    pub width: u32,
    pub height: u32,
    pub fps: f64,
}

impl H264Format {
    pub const MAX_FPS: i32 = 5;

    pub fn from_capture(width: u32, height: u32, capture_fps: f64) -> Self {
        let factor = (640.0 / width.max(height) as f64).min(1.0);
        // Both dimensions must be even for subsampled H.264.
        let even = |pixels| (((pixels as f64 * factor).round() as u32).max(2) / 2) * 2;
        Self {
            width: even(width),
            height: even(height),
            fps: capture_fps.min(Self::MAX_FPS.into()),
        }
    }
}

/// The ways this robot can encode what it streams, and the gate on the expensive one.
///
/// Both are held rather than one chosen at startup, because `media.stream` names an encoding per
/// call: H.264 by default, and JPEG for a receiver that reconnects constantly enough to care more
/// about starting instantly than about bytes.
pub struct Encoders {
    pub jpeg: Encode,
    /// `None` on a board with no H.264 encoder at all, where asking for it is refused with that
    /// as the reason rather than accepted and silently served as JPEG.
    pub h264: Option<(Encode, H264Format)>,
    /// Opens and shuts the H.264 branch's valve. `true` on start, `false` on stop.
    pub gate: Option<Arc<dyn Fn(bool) + Send + Sync>>,
}

/// The robot's frame stream: at most one, started and stopped by `media.stream`.
///
/// **One at a time**, and unlike the media path that is a resource decision rather than a
/// protocol one: every frame costs a colour conversion and a JPEG on a CPU that is also running a
/// control loop, so two receivers would be two of that. A second `media.stream` replaces the
/// first, which is also the only way to change the rate without a stop.
pub struct Streamer {
    encoders: Encoders,
    producer: crate::producer::Producer,
    /// Physical mount angle and rotation still required by the raw H.264 branch.
    mount_rotate: u32,
    remaining_rotate: u32,
    timings: Timings,
    live: std::sync::Mutex<Option<Live>>,
}

struct Live {
    config: Config,
    format: Option<H264Format>,
    rotate: u32,
    gate: Option<Arc<dyn Fn(bool) + Send + Sync>>,
    network: tokio::task::JoinHandle<()>,
    encoder: Option<std::thread::JoinHandle<()>>,
    running: Arc<AtomicBool>,
    counters: Arc<Counters>,
}

impl Drop for Live {
    fn drop(&mut self) {
        self.running.store(false, Ordering::Release);
        self.network.abort();
        if let Some(gate) = &self.gate {
            gate(false);
        }
        if let Some(encoder) = self.encoder.take() {
            encoder.thread().unpark();
            let _ = encoder.join();
        }
    }
}

impl Streamer {
    pub fn new(
        encoders: Encoders,
        producer: crate::producer::Producer,
        mount_rotate: u32,
        remaining_rotate: u32,
    ) -> Self {
        Self {
            encoders,
            producer,
            mount_rotate,
            remaining_rotate,
            timings: Timings::default(),
            live: std::sync::Mutex::new(None),
        }
    }

    #[cfg(test)]
    fn with_timings(mut self, timings: Timings) -> Self {
        self.timings = timings;
        self
    }

    /// Start streaming, replacing whatever was streaming before.
    pub fn start(&self, mut config: Config) -> Result<serde_json::Value, String> {
        if config.url.is_empty() {
            return Err("no url to stream to".to_owned());
        }
        use tokio_tungstenite::tungstenite::client::IntoClientRequest;
        let request = config
            .url
            .as_str()
            .into_client_request()
            .map_err(|e| format!("invalid frame receiver URL: {e}"))?;
        if !matches!(request.uri().scheme_str(), Some("ws" | "wss")) {
            return Err("frame receiver URL must use ws:// or wss://".to_owned());
        }
        if !(1..=100).contains(&config.quality) {
            return Err("quality is 1..=100".to_owned());
        }

        // Record the destination requested by the local peer before starting the stream.
        tracing::info!(
            url = %config.url, fps = config.fps, longest = config.longest,
            "asked to stream frames out"
        );

        let (encode, format, rotate) = match config.encoding {
            Encoding::Jpeg => {
                config.fps = 1.0 / config.interval().as_secs_f64();
                (Arc::clone(&self.encoders.jpeg), None, 0)
            }
            Encoding::H264 => {
                let (encode, format) =
                    self.encoders.h264.as_ref().ok_or_else(|| {
                        "this robot has no H.264 encoder; request jpeg".to_owned()
                    })?;
                config.fps = format.fps;
                config.longest = format.width.max(format.height);
                (Arc::clone(encode), Some(*format), self.remaining_rotate)
            }
        };

        let mut live = self.live.lock().expect("not poisoned");
        drop(live.take());
        if let Some(gate) = &self.encoders.gate {
            gate(config.encoding == Encoding::H264);
        }

        let running = Arc::new(AtomicBool::new(true));
        let counters = Arc::new(Counters::default());
        // Two deep: the newest frame and one in flight. A model wants the freshest picture, so a
        // frame encoded while the socket is behind is dropped rather than queued — a backlog is
        // latency that never comes back, and `Counters::dropped` is how a caller sees it happening.
        let (to_socket, from_encoder) = tokio::sync::mpsc::channel::<Unit>(2);

        let interval = config.interval();
        let for_encoder = config.clone();
        let encoding = Arc::clone(&running);
        let counted = Arc::clone(&counters);
        let encoder = std::thread::Builder::new()
            .name("frame-stream".to_owned())
            .spawn(move || {
                // Set after a drop on a predicted stream: everything until the next keyframe
                // would decode against a frame the receiver never got, so it is skipped rather
                // than sent. For JPEG this never becomes true — every unit is a keyframe.
                let mut awaiting_key = false;

                while encoding.load(Ordering::Acquire) {
                    let began = std::time::Instant::now();
                    if let Some(unit) = encode(&for_encoder) {
                        if awaiting_key && !unit.keyframe {
                            counted.dropped.fetch_add(1, Ordering::Relaxed);
                            continue;
                        }
                        awaiting_key = false;
                        match to_socket.try_send(unit) {
                            Ok(()) => {}
                            Err(tokio::sync::mpsc::error::TrySendError::Full(_)) => {
                                counted.dropped.fetch_add(1, Ordering::Relaxed);
                                // A gap has happened. On a predicted stream the only safe thing
                                // to send next is a keyframe.
                                awaiting_key = for_encoder.encoding == Encoding::H264;
                            }
                            // The pump is gone, so there is nowhere left to send.
                            Err(tokio::sync::mpsc::error::TrySendError::Closed(_)) => return,
                        }
                    }
                    // Zero for a source that paces itself: an H.264 appsink blocks until the
                    // encoder produces, and `videorate` upstream is what limits the rate. Sleeping
                    // on top of that would only add latency to frames that already exist.
                    if let Some(rest) = interval.checked_sub(began.elapsed()) {
                        std::thread::park_timeout(rest);
                    }
                }
            })
            .map_err(|e| {
                if let Some(gate) = &self.encoders.gate {
                    gate(false);
                }
                format!("no thread for the frame stream: {e}")
            })?;

        let network = tokio::spawn(pump(
            config.url.clone(),
            hello(&config, &self.producer, format, rotate, self.mount_rotate),
            from_encoder,
            Arc::clone(&counters),
            Arc::clone(&running),
            self.timings,
        ));

        let answer = describe(Some((&config, format, rotate)), &counters);
        *live = Some(Live {
            config,
            format,
            rotate,
            gate: self.encoders.gate.clone(),
            network,
            encoder: Some(encoder),
            running,
            counters,
        });
        Ok(answer)
    }

    /// Stop streaming. Answers whether there was anything to stop.
    pub fn stop(&self) -> serde_json::Value {
        let mut live = self.live.lock().expect("not poisoned");
        let was = live.take().map(|session| session.config.url.clone());
        match &was {
            Some(url) => tracing::info!(%url, "the frame stream was stopped"),
            None => tracing::debug!("nothing was streaming"),
        }
        serde_json::json!({ "streaming": false, "was": was })
    }

    /// What is streaming and how it is going.
    pub fn status(&self) -> serde_json::Value {
        let live = self.live.lock().expect("not poisoned");
        match live.as_ref() {
            None => describe(None, &Counters::default()),
            Some(live) => describe(
                Some((&live.config, live.format, live.rotate)),
                &live.counters,
            ),
        }
    }
}

fn describe(
    config: Option<(&Config, Option<H264Format>, u32)>,
    counters: &Counters,
) -> serde_json::Value {
    let mut answer = serde_json::json!({
        "streaming": config.is_some(),
        "sent": counters.sent.load(Ordering::Relaxed),
        "dropped": counters.dropped.load(Ordering::Relaxed),
        "replies": counters.replies.load(Ordering::Relaxed),
        "reconnects": counters.reconnects.load(Ordering::Relaxed),
        "connected": counters.connected.load(Ordering::Relaxed),
    });
    if let Some((config, format, rotate)) = config {
        answer["encoding"] = config.encoding.wire_name().into();
        answer["rotate"] = rotate.into();
        if let Some(format) = format {
            answer["width"] = format.width.into();
            answer["height"] = format.height.into();
        }
        answer["url"] = config.url.clone().into();
        answer["fps"] = config.fps.into();
        answer["longest"] = config.longest.into();
        answer["quality"] = config.quality.into();
    }
    answer
}

/// The line that opens a stream, so a receiver knows what it is about to be sent.
fn hello(
    config: &Config,
    producer: &crate::producer::Producer,
    format: Option<H264Format>,
    rotate: u32,
    mount_rotate: u32,
) -> String {
    let mut message = serde_json::json!({
        "type": "hello",
        "robot": {
            "name": producer.name,
            "serial": producer.serial,
            "release": producer.release,
            "api_version": producer.api_version,
            "kind": "wonderduck",
        },
        "frames": {
            "encoding": config.encoding.wire_name(),
            "longest": config.longest,
            "fps": config.fps,
            "quality": config.quality,
            "rotate": rotate,
            "mount_rotate": mount_rotate,
            // H.264 only, and stated because it decides how a receiver frames what arrives: one
            // WebSocket message is one access unit, with SPS and PPS repeated in front of every
            // keyframe (`h264parse config-interval=-1`), so a receiver that joins mid-stream needs
            // nothing from the messages it missed.
            "annexb": config.encoding == Encoding::H264,
        },
    });
    if let Some(format) = format {
        message["frames"]["width"] = format.width.into();
        message["frames"]["height"] = format.height.into();
    }
    message.to_string()
}

/// The linux half for H.264: take the next access unit the branch's encoder produced.
///
/// Nothing is converted or copied here beyond the unit itself — the VPU did the work, upstream of
/// an appsink — which is the whole reason to prefer this over JPEG on a board. The rate was
/// imposed by a `videorate` in the branch, so this blocks until there is something and never
/// paces anything itself ([`Config::interval`] returns zero for it).
///
/// Opening the valve is [`Encoders::gate`]'s job rather than this closure's, so that a stream
/// which stops shuts it again: a second encoder running for nobody is what the valve exists to
/// prevent.
#[cfg(any(target_os = "linux", feature = "gstreamer"))]
pub fn h264_encoder(branch: crate::pipeline::StreamBranch) -> Encode {
    Arc::new(move |_config: &Config| {
        let (bytes, keyframe) = branch.encoded.next_unit()?;
        Some(Unit { bytes, keyframe })
    })
}

/// The linux half: read a frame off the tee, turn it upright, and JPEG it.
///
/// The encoder thread requests a fresh frame for each sample and applies the mount rotation.
#[cfg(any(target_os = "linux", feature = "gstreamer"))]
pub fn jpeg_encoder(frames: crate::pipeline::Frames, turn: uyvy::Turn) -> Encode {
    // Reused across frames: at 640×480 the RGB buffer is 920 KB, and allocating that five times a
    // second forever is a page fault storm for no reason. A `Mutex` because `Encode` is `Fn` — one
    // thread ever takes it, so it is uncontended by construction.
    let scratch = std::sync::Mutex::new((Vec::<u8>::new(), Vec::<u8>::new()));

    Arc::new(move |config: &Config| {
        let frame = frames.next_frame()?;
        if frame.format != crate::pipeline::CAPTURE_FORMAT {
            // The caps changed under us. Refusing beats encoding one format as another, which
            // produces a picture that is wrong in a way a receiver cannot detect.
            tracing::warn!(
                format = frame.format,
                expected = crate::pipeline::CAPTURE_FORMAT,
                "not streaming a frame in a format this encoder does not know"
            );
            return None;
        }

        let mut held = scratch.lock().expect("not poisoned");
        let (rgb, jpeg) = &mut *held;
        let (width, height) = uyvy::rgb_from_uyvy(
            &frame.data,
            frame.width as usize,
            frame.height as usize,
            config.longest as usize,
            turn,
            rgb,
        );

        jpeg.clear();
        let encoder =
            image::codecs::jpeg::JpegEncoder::new_with_quality(&mut *jpeg, config.quality);
        match encoder.write_image(
            rgb,
            width as u32,
            height as u32,
            image::ExtendedColorType::Rgb8,
        ) {
            // Every JPEG is a keyframe by construction, which is the property that makes this
            // encoding worth keeping: a receiver that reconnects can decode the very next
            // message, where H.264 has to wait for one.
            Ok(()) => Some(Unit {
                bytes: jpeg.clone(),
                keyframe: true,
            }),
            Err(e) => {
                tracing::warn!(error = %e, "a frame would not encode");
                None
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use tokio::io::AsyncReadExt;
    use tokio::net::TcpListener;
    use tokio::time::timeout;
    use tokio_tungstenite::tungstenite::Error;
    use tokio_tungstenite::tungstenite::handshake::server::{Request, Response};
    use tokio_tungstenite::tungstenite::http::{StatusCode, header};

    fn streamer(gate: Arc<AtomicBool>, timings: Timings) -> Streamer {
        let encode: Encode = Arc::new(|_| {
            std::thread::sleep(Duration::from_millis(5));
            None
        });
        let producer = crate::producer::Producer {
            name: None,
            serial: None,
            release: "test".into(),
            api_version: 1,
            simulated: true,
        };
        Streamer::new(
            Encoders {
                jpeg: encode.clone(),
                h264: Some((encode, H264Format::from_capture(1280, 720, 30.0))),
                gate: Some(Arc::new(move |open| gate.store(open, Ordering::SeqCst))),
            },
            producer,
            90,
            90,
        )
        .with_timings(timings)
    }

    fn config(listener: &TcpListener, encoding: Encoding) -> Config {
        Config {
            url: format!("ws://{}/frames", listener.local_addr().unwrap()),
            encoding,
            longest: 320,
            fps: 10.0,
            quality: 80,
        }
    }

    #[tokio::test]
    async fn stalled_handshake_retries_and_stop_closes_the_current_socket() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).await.unwrap();
        let gate = Arc::new(AtomicBool::new(false));
        let timings = Timings {
            io_timeout: Duration::from_millis(150),
            backoff_start: Duration::from_millis(5),
            jitter: 0.0,
            ..Timings::default()
        };
        let streamer = streamer(gate.clone(), timings);
        let config = config(&listener, Encoding::H264);
        let answer = streamer.start(config.clone()).unwrap();
        assert_eq!(answer["width"], 640);
        assert_eq!(answer["height"], 360);
        assert_eq!(answer["longest"], 640);
        assert_eq!(answer["fps"], 5.0);
        assert_eq!(answer["rotate"], 90);
        assert!(gate.load(Ordering::SeqCst));
        let (mut first, _) = listener.accept().await.unwrap();
        let mut handshake = vec![];
        timeout(Duration::from_secs(2), first.read_to_end(&mut handshake))
            .await
            .unwrap()
            .unwrap();
        assert!(handshake.starts_with(b"GET /frames "));
        let (mut second, _) = listener.accept().await.unwrap();
        assert!(streamer.status()["reconnects"].as_u64().unwrap() >= 1);
        assert_eq!(streamer.stop()["was"], config.url);
        handshake.clear();
        timeout(Duration::from_secs(2), second.read_to_end(&mut handshake))
            .await
            .unwrap()
            .unwrap();
        assert!(!gate.load(Ordering::SeqCst));
    }

    #[tokio::test]
    async fn replacing_a_stream_cancels_its_handshake_and_reports_the_new_format() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).await.unwrap();
        let gate = Arc::new(AtomicBool::new(false));
        let streamer = streamer(gate.clone(), Timings::default());
        streamer.start(config(&listener, Encoding::H264)).unwrap();
        let (mut original, _) = listener.accept().await.unwrap();
        let status = streamer.start(config(&listener, Encoding::Jpeg)).unwrap();
        assert!(!gate.load(Ordering::SeqCst));
        assert_eq!(status["encoding"], "jpeg");
        assert_eq!(status["rotate"], 0);
        let mut request = vec![];
        timeout(Duration::from_secs(2), original.read_to_end(&mut request))
            .await
            .unwrap()
            .unwrap();
        let (tcp, _) = listener.accept().await.unwrap();
        let mut peer = tokio_tungstenite::accept_async(tcp).await.unwrap();
        let hello = peer.next().await.unwrap().unwrap().into_text().unwrap();
        let hello: serde_json::Value = serde_json::from_str(&hello).unwrap();
        assert_eq!(hello["frames"]["mount_rotate"], 90);
        assert_eq!(hello["frames"]["rotate"], 0);
        streamer.stop();
    }

    #[tokio::test]
    async fn a_new_receiver_gets_the_actual_h264_format_and_starts_on_a_keyframe() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).await.unwrap();
        let mut streamer = streamer(Arc::new(AtomicBool::new(false)), Timings::default());
        let count = std::sync::atomic::AtomicUsize::new(0);
        let format = H264Format::from_capture(720, 1280, 3.0);
        streamer.encoders.h264 = Some((
            Arc::new(move |_| {
                std::thread::sleep(Duration::from_millis(10));
                let keyframe = count.fetch_add(1, Ordering::Relaxed) % 3 == 2;
                Some(Unit {
                    bytes: vec![u8::from(keyframe)],
                    keyframe,
                })
            }),
            format,
        ));
        streamer.remaining_rotate = 0;
        streamer.start(config(&listener, Encoding::H264)).unwrap();
        let (tcp, _) = listener.accept().await.unwrap();
        let mut peer = tokio_tungstenite::accept_async(tcp).await.unwrap();
        let hello = peer.next().await.unwrap().unwrap().into_text().unwrap();
        let hello: serde_json::Value = serde_json::from_str(&hello).unwrap();
        assert_eq!(hello["frames"]["width"], 360);
        assert_eq!(hello["frames"]["height"], 640);
        assert_eq!(hello["frames"]["fps"], 3.0);
        assert_eq!(hello["frames"]["rotate"], 0);
        let first = timeout(Duration::from_secs(2), peer.next())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        assert_eq!(first.into_data().as_ref(), &[1]);
        streamer.stop();
    }

    #[tokio::test]
    async fn a_stalled_frame_write_times_out() {
        use tokio_tungstenite::tungstenite::{Message, protocol::Role};
        let (writer, _unread) = tokio::io::duplex(32);
        let mut socket =
            tokio_tungstenite::WebSocketStream::from_raw_socket(writer, Role::Client, None).await;
        let result = send(
            &mut socket,
            Message::Binary(vec![0; 128].into()),
            Duration::from_millis(20),
        )
        .await;
        assert_eq!(result.unwrap_err(), "write timed out");
    }

    #[tokio::test(flavor = "multi_thread", worker_threads = 2)]
    async fn concurrent_changes_keep_the_gate_in_sync_with_the_selected_stream() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).await.unwrap();
        let gate = Arc::new(AtomicBool::new(false));
        let streamer = Arc::new(streamer(gate.clone(), Timings::default()));
        let mut workers = Vec::new();
        let barrier = Arc::new(std::sync::Barrier::new(3));
        for action in [Some(Encoding::H264), Some(Encoding::Jpeg), None] {
            let streamer = streamer.clone();
            let barrier = barrier.clone();
            let config = action.map(|encoding| config(&listener, encoding));
            workers.push(tokio::task::spawn_blocking(move || {
                barrier.wait();
                match config {
                    Some(config) => streamer.start(config).unwrap(),
                    None => streamer.stop(),
                }
            }));
        }
        for worker in workers {
            worker.await.unwrap();
        }
        let status = streamer.status();
        assert_eq!(gate.load(Ordering::SeqCst), status["encoding"] == "h264");
        streamer.start(config(&listener, Encoding::H264)).unwrap();
        drop(streamer);
        assert!(!gate.load(Ordering::SeqCst));
    }

    #[tokio::test]
    #[allow(clippy::result_large_err)] // tungstenite's callback signature
    async fn frame_receiver_gets_an_anonymous_handshake() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).await.unwrap();
        let address = listener.local_addr().unwrap();
        let receiver = async {
            let (tcp, _) = listener.accept().await.unwrap();
            tokio_tungstenite::accept_hdr_async(tcp, |request: &Request, response: Response| {
                assert_eq!(request.uri().path(), "/frames");
                assert_eq!(request.headers()[header::HOST], address.to_string());
                assert!(!request.headers().contains_key(header::AUTHORIZATION));
                Ok(response)
            })
            .await
            .unwrap();
        };
        let url = format!("ws://{address}/frames");
        let (result, ()) = tokio::join!(connect(&url), receiver);
        result.unwrap();
    }

    #[tokio::test]
    #[allow(clippy::result_large_err)] // tungstenite's callback signature
    async fn redirect_to_another_frame_receiver_is_not_followed() {
        let listener = TcpListener::bind(("127.0.0.1", 0)).await.unwrap();
        let address = listener.local_addr().unwrap();
        let other = TcpListener::bind(("127.0.0.1", 0)).await.unwrap();
        let location = format!("ws://{}/frames", other.local_addr().unwrap());
        let receiver = async {
            let (tcp, _) = listener.accept().await.unwrap();
            tokio_tungstenite::accept_hdr_async(tcp, |_: &Request, _: Response| {
                Err(Response::builder()
                    .status(StatusCode::TEMPORARY_REDIRECT)
                    .header(header::LOCATION, location)
                    .body(None)
                    .unwrap())
            })
            .await
            .unwrap_err();
        };
        let url = format!("ws://{address}/frames");
        tokio::select! {
            (result, ()) = async { tokio::join!(connect(&url), receiver) } => {
                assert!(matches!(result, Err(Error::Http(response)) if response.status() == StatusCode::TEMPORARY_REDIRECT));
            }
            _ = other.accept() => panic!("connected to the redirect target"),
        }
    }
}
