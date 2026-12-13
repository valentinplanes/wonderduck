//! Local controls, configuration and diagnostics for WonderDuck.

use std::io::{BufRead, BufReader, Write};
use std::os::unix::net::UnixStream;
use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::time::{Duration, Instant};

use clap::{CommandFactory, Parser, Subcommand};
use duck_ipc_proto as proto;
use robotd_params::Slot;

mod camera;
mod cells;
mod configure;
mod duck;
mod frame;
mod imu_view;
mod legcal;
mod monitor;
mod path_map;
/// Exit codes. Stable — CI asserts on these.
mod exit {
    pub const OK: u8 = 0;
    pub const FAILED: u8 = 1;
    /// Bad usage. Matches clap's own convention.
    pub const USAGE: u8 = 2;
    /// The local daemon could not be reached.
    pub const UNREACHABLE: u8 = 3;
    /// Another operation is in flight.
    pub const BUSY: u8 = 4;
    /// The daemon refused the requested operation.
    pub const REFUSED: u8 = 5;
    /// Not permitted to change this robot. Distinct from REFUSED: the request was
    /// well-formed and applicable, the caller just isn't allowed — so the fix is
    /// "run as root / ask an administrator", not "try something else".
    pub const DENIED: u8 = 6;
}

#[derive(Parser, Debug)]
#[command(
    name = "robotctl",
    about = "Local robot control",
    version,
    subcommand_required = true,
    arg_required_else_help = true
)]
struct Cli {
    /// Path to the robotd socket.
    #[arg(long, global = true, default_value = "/run/robotd.sock")]
    robot_socket: PathBuf,

    /// Where the pad's button bindings live — the same file everything else is configured in.
    #[arg(long, global = true, default_value = robotd_params::DEFAULT_PATH)]
    pad_config: PathBuf,

    /// Path to `padd`'s raw input tap, which `monitor` reads the pad's own event stream from.
    ///
    /// Optional in the only sense that matters: nothing fails when it is absent. `monitor` says the
    /// tap is not there and carries on showing the robot.
    #[arg(long, global = true, default_value = proto::socket::PAD)]
    pad_socket: PathBuf,

    /// Path to `tofd`'s depth stream, which `monitor` draws the ToF matrix from.
    ///
    /// Optional in the same sense as the pad tap, and more often absent: most ducks
    /// have no ToF fitted, and `monitor` says so in the block rather than failing.
    #[arg(long, global = true, default_value = proto::socket::TOF)]
    tof_socket: PathBuf,

    /// Local camera snapshot socket.
    #[arg(long, global = true, default_value = proto::socket::MEDIA)]
    media_socket: PathBuf,

    #[command(subcommand)]
    namespace: Namespace,
}

#[derive(Subcommand, Debug)]
enum Namespace {
    /// Save one fresh raw UYVY frame; geometry is printed to stderr.
    Frame {
        #[arg(long, default_value = "frame.uyvy")]
        output: PathBuf,
    },
    /// Power to the joints: stand the robot up, or let it go.
    ///
    /// Served by `robotd`, which owns the motor bus — so unlike `robotd init` these need no daemon
    /// stopped and cannot corrupt the bus by writing to it at the same time as the control loop.
    #[command(subcommand_required = true, arg_required_else_help = true)]
    Robot {
        #[command(subcommand)]
        command: RobotCommand,
    },

    /// Play this robot's quack. The loudest way to tell ducks apart: every robot's voice
    /// is generated from its SoC serial, so the one that answers — in a voice that is only
    /// its own — is the one you're SSH'd into.
    Quack,

    /// Edit robotd's config (/etc/robot/robotd.toml) without reading a wall of comments.
    ///
    /// Every key the daemon knows, feature switches first, current value against default, one
    /// line of doc. SPACE toggles, ENTER edits, u reverts to default. Comments and anything
    /// this build does not know survive untouched, and nothing is written that robotd's own
    /// validation would reject. The config is read once at robotd's startup, so saving offers
    /// a restart. The file is root-owned: run as `sudo robotctl configure` to write.
    Configure {
        /// The file to edit. The default is where a provisioned robot keeps it.
        #[arg(long, default_value = robotd_params::DEFAULT_PATH)]
        file: PathBuf,

        /// Print what this robot changes from the defaults, and exit.
        ///
        /// The question support asks first, answerable over ssh without a full-screen editor.
        /// A robot nobody has touched prints nothing, which is the answer.
        #[arg(long)]
        list: bool,

        /// With `--list`, emit JSON for a support bundle.
        #[arg(long, requires = "list")]
        json: bool,
    },

    /// Inspect and change gamepad button bindings.
    #[command(subcommand_required = true, arg_required_else_help = true)]
    Pad {
        #[command(subcommand)]
        command: PadCommand,
    },
    /// Manage local motion policy files and skills.
    #[command(subcommand_required = true, arg_required_else_help = true)]
    Policy {
        #[command(subcommand)]
        command: PolicyCommand,

        /// The config a change is written to. The default is where a provisioned robot keeps it.
        #[arg(long, default_value = robotd_params::DEFAULT_PATH)]
        file: PathBuf,
    },
    /// View live robot, gamepad, depth and camera data.
    Monitor {
        /// Frames per second. The robot decimates server-side, so asking for less genuinely
        /// costs it less.
        #[arg(long, default_value_t = 10)]
        hz: u32,

        /// One JSON object per line, for piping somewhere.
        #[arg(long)]
        json: bool,
    },
    /// Estimate leg joint zero offsets from a standing recording. Measures and proposes only.
    ///
    /// Record with `robotctl monitor --json --hz 20 > stand.jsonl` while the robot stands still,
    /// ideally a few different still postures (look around, lean). Fits the offsets that make both
    /// soles flat, level and fixed relative to each other, and estimates the weight on each foot
    /// from servo load. Never moves the robot and never writes a servo.
    Legcal {
        /// The recording: `robotctl monitor --json` lines.
        recording: PathBuf,
    },
    /// Report robot health, camera statistics and running software.
    Health {
        /// Machine-readable output, for scripts and support bundles.
        #[arg(long)]
        json: bool,
    },
    /// Report the builds of robotctl and the local daemons.
    Version {
        /// Machine-readable output, for support bundles and scripts.
        #[arg(long)]
        json: bool,
    },
    /// Generate shell completions.
    Completions {
        /// bash, zsh, fish, elvish or powershell.
        shell: clap_complete::Shell,
    },
}

#[derive(Subcommand, Debug)]
enum RobotCommand {
    /// Power the joints and hold their current pose.
    ///
    /// When robotd runs with --init-home, this moves the joints to HOME instead.
    ///
    /// Works whatever gravity says — a robot lying on the floor is exactly the one that
    /// needs it, and being down never refuses anything.
    Init {
        #[arg(long)]
        json: bool,
    },

    /// Hand the robot to its policy, or take it back.
    ///
    /// `init` powers the joints and holds the current pose by default; `enable` then gives control
    /// to the policy, which may move the robot. With --init-home, initialization first moves HOME.
    ///
    /// The console has had this button since it existed; the CLI did not, which is a gap nobody
    /// noticed until a robot with no hands to hold it needed one.
    Enable {
        /// Take it back: the policy stops driving and the robot holds its pose.
        #[arg(long)]
        off: bool,
        /// Flip whichever state it is in — what Start does, and what a client cannot get right by
        /// remembering, because the robot's state moves without asking it.
        #[arg(long, conflicts_with = "off")]
        toggle: bool,
        #[arg(long)]
        json: bool,
    },

    /// Cut power to the joints.
    ///
    /// **The robot collapses** if nothing is holding it. This is what you want before picking it up
    /// or putting it away, and it is the only way back to limp short of cutting power.
    ///
    /// Not the same as stopping: `robot.stop` zeroes the velocity and keeps the robot standing, and
    /// pressing Start again disables the policy while still holding the pose.
    Relax {
        /// Let go without asking.
        #[arg(long)]
        yes: bool,
        #[arg(long)]
        json: bool,
    },

    /// Request a servo reboot from the active motor backend.
    ///
    /// Physical HX servos do not support this command. The daemon refuses the request
    /// and leaves torque unchanged. On a backend that supports a reboot, support the
    /// robot before sending it: torque is released on every joint, including when
    /// only specific IDs are requested.
    RebootMotors {
        /// Servo ids, space separated. None means all.
        ids: Vec<u8>,
        #[arg(long)]
        json: bool,
    },

    /// Run a one-shot skill by name — `roulade`, `kick_left`, `ground_pick`, `sit_toggle`, or
    /// whatever else this robot has.
    ///
    /// Not a fixed list any more: the one-shots are config, so a robot answers to the names in
    /// its own `[[policy.skill]]` entries. `robotctl monitor` names them, and an unknown one is
    /// refused with the ones this robot does have.
    ///
    /// The same requests the gamepad's buttons send, for a bench without a pad. The policy must
    /// be enabled and driving.
    Do {
        skill: String,
        #[arg(long)]
        json: bool,
    },

    /// Report the current walking mode.
    Mode {
        #[arg(long)]
        json: bool,
    },

    /// Point the camera at a trunk-frame point: X forward, Y left, Z up, metres.
    ///
    /// The daemon runs the gaze IK against its own robot model and moves the head — no sign
    /// conventions to remember. `robotctl robot look 1 0 0` looks straight ahead;
    /// `1 0.5 -0.1` looks ahead-left and slightly down. A point beyond the head's reach gets
    /// the closest gaze the joints allow, and says so.
    // `allow_negative_numbers`, or `look 0.3 0 -0.3` reads `-0.3` as a flag —
    // and looking down is the single most common thing to ask a duck.
    #[command(allow_negative_numbers = true)]
    Look {
        x: f64,
        y: f64,
        z: f64,
        /// Neck posture to aim around, radians. The IK holds it rather than solving it.
        #[arg(long, default_value_t = 0.0)]
        neck_pitch: f64,
        #[arg(long)]
        json: bool,
    },
}

/// `robotctl quack` — the loudest way to tell ducks apart. SSH into one, quack it, and the
/// robot that answers in its own voice is the one you're talking to: every voice bank is
/// seeded from the SoC serial, so the voice itself is an identity.
fn run_quack(socket: &Path) -> Result<(), Failure> {
    let mut client = Client::connect_to("robotd", socket)?;
    client.hello()?;
    let result = result_of(client.call(&proto::Call::RobotSound(proto::SoundParams {
        tag: proto::SoundTag::Chirp,
        hold: None,
    }))?)?;
    let outcome: proto::IntentResult = decode(&result)?;
    if !outcome.accepted {
        let reason = outcome
            .reason
            .unwrap_or_else(|| "the robot refused".to_owned());
        return Err(Failure::new(exit::REFUSED, reason));
    }
    println!("🦆");
    Ok(())
}

#[derive(Subcommand, Debug)]
enum PadCommand {
    /// What each of the pad's one-shot buttons runs.
    ///
    /// Six are bindable: `a`, `b`, `x`, `y`, `lb`, `rb`. The rest are not skills — Start
    /// toggles the policy, Y and B change what the sticks mean, held Select powers the robot
    /// off — and the button that stops a robot is the one worth not being able to lose.
    Bindings {
        #[arg(long)]
        json: bool,
    },

    /// Put a skill on a button.
    ///
    /// `robotctl pad bind a polite-bow`. The name is one of this robot's skills — `robotctl
    /// policy list` names them — and an empty name switches the button off. `padd` notices
    /// within a second; nothing needs restarting.
    Bind {
        /// `a`, `x`, `lb` or `rb` — the *bumpers*, since the analog triggers are the mouth and
        /// the quack, or `y` for another skill.
        button: String,
        /// A skill this robot has, or `""` to leave the button doing nothing.
        skill: String,
        #[arg(long)]
        json: bool,
    },

    /// Put a button back to what it does on a robot nobody has configured. Omit the button
    /// for all five.
    ///
    /// The undo for a session of trying skills, and the same shape as `robotctl policy reset`.
    Reset {
        /// Which button. Omit to reset all five.
        button: Option<String>,
        #[arg(long)]
        json: bool,
    },
}

#[derive(Subcommand, Debug)]
enum PolicyCommand {
    /// What each slot is running, and where that file came from.
    List {
        /// Emit JSON instead of a table.
        #[arg(long)]
        json: bool,
    },
    /// Load a local policy file into a slot.
    Load {
        /// Motion policy slot, such as walk, stand or velstand.
        slot: String,
        /// A local policy path, or none to disable the slot.
        source: String,
        #[arg(long)]
        json: bool,
    },

    /// Add a local one-shot skill.
    Add {
        /// What to call it. This is what `robotctl robot do <name>` and a pad button will use.
        name: String,
        /// A local policy path, or none to disable a built-in skill.
        source: String,
        /// Seconds to run the skill.
        #[arg(long)]
        hold: Option<f64>,
        /// Seconds spent returning to a safe pose before handing back, and the twist to hold
        /// while doing it — `--unwind 3.0` with `--unwind-command 0,1,0`.
        #[arg(long)]
        unwind: Option<f64>,
        /// The twist fed while it runs, as three comma-separated numbers. Zeros unless given,
        /// which is what every one-shot published so far expects.
        #[arg(long, value_name = "X,Y,Z")]
        command: Option<String>,
        /// The twist fed while it unwinds. Zeros unless given.
        #[arg(long, value_name = "X,Y,Z")]
        unwind_command: Option<String>,
        #[arg(long)]
        json: bool,
    },

    /// Remove a one-shot skill by name.
    ///
    /// A skill this robot's release ships — `roulade`, the kicks — comes back, since removing
    /// the config entry only removes the override. Switching one off for good is
    /// `policy add <name> none`.
    Remove {
        name: String,
        #[arg(long)]
        json: bool,
    },

    /// Put a slot back to the policy this robot shipped with. Omit the slot for all of them.
    ///
    /// The undo, and the way out of a robot that walks badly: `robotctl policy reset` with no
    /// arguments returns every slot at once, which restores the configured defaults.
    Reset {
        /// Which slot. Omit to reset all slots.
        slot: Option<String>,
        #[arg(long)]
        json: bool,
    },
}

fn unreachable_hint(service: &str, path: &std::path::Path, e: &std::io::Error) -> String {
    use std::io::ErrorKind;

    let head = format!("cannot reach {service} at {}: {e}", path.display());
    match e.kind() {
        ErrorKind::PermissionDenied => format!(
            "{head}\n\
             The socket refused this user rather than being absent, so {service} is running\n\
             and this is group membership, not a crash. It is root:robot mode 0660, and a\n\
             process's groups are fixed when it starts — so a group added since this shell\n\
             began is not in it. Installing adds the operator to `robot`, so usually:\n\
             \x20 newgrp robot\n\
             Check with `id -nG`; a new login has it already. If `robot` is not there at all,\n\
             `sudo usermod -aG robot $USER` and log out. `sudo robotctl …` works regardless."
        ),
        // ENOENT: nothing at that path. Either the daemon never started, or it is listening
        // somewhere else — which is worth naming, because `--robot-socket` and the `robot_socket`
        // setting both move it and neither leaves a trace at the default path.
        ErrorKind::NotFound => format!(
            "{head}\n\
             Nothing is listening at that path. Is the service running, and is this the \
             socket it was told to use?  systemctl status {service}"
        ),
        // A socket file with no listener: the usual cause is a daemon that died without
        // cleaning up, so the file outlives the process that made it.
        ErrorKind::ConnectionRefused => format!(
            "{head}\n\
             The socket file is there but nothing is accepting on it, which is what a daemon \
             that died leaves behind.  systemctl status {service}"
        ),
        _ => format!("{head}\nIs the service running?  systemctl status {service}"),
    }
}

/// A blocking connection to a local JSON-RPC daemon.
struct Client {
    reader: BufReader<UnixStream>,
    writer: UnixStream,
    next_id: u64,
    /// Used in connection errors and protocol-version warnings.
    service: &'static str,
}

impl Client {
    fn connect_to(service: &'static str, path: &std::path::Path) -> Result<Self, Failure> {
        let stream = UnixStream::connect(path)
            .map_err(|e| Failure::new(exit::UNREACHABLE, unreachable_hint(service, path, &e)))?;
        let writer = stream
            .try_clone()
            .map_err(|e| Failure::new(exit::FAILED, format!("could not split the socket: {e}")))?;
        Ok(Self {
            reader: BufReader::new(stream),
            writer,
            next_id: 1,
            service,
        })
    }

    fn send(&mut self, request: &proto::Request) -> Result<(), Failure> {
        let mut line = serde_json::to_vec(request)
            .map_err(|e| Failure::new(exit::FAILED, format!("could not encode request: {e}")))?;
        line.push(b'\n');
        self.writer
            .write_all(&line)
            .and_then(|()| self.writer.flush())
            .map_err(|e| Failure::new(exit::UNREACHABLE, format!("could not send request: {e}")))
    }

    /// Wait for the matching response, ignoring asynchronous notifications.
    fn call(&mut self, call: &proto::Call) -> Result<proto::Response, Failure> {
        let id = proto::Id::Number(self.next_id);
        self.next_id += 1;
        self.send(&proto::Request::call(id.clone(), call))?;

        loop {
            let mut buf = String::new();
            let read = self
                .reader
                .read_line(&mut buf)
                .map_err(|e| Failure::new(exit::UNREACHABLE, format!("connection lost: {e}")))?;
            if read == 0 {
                return Err(Failure::new(
                    exit::UNREACHABLE,
                    format!("{} closed the connection", self.service),
                ));
            }
            let trimmed = buf.trim();
            if trimmed.is_empty() {
                continue;
            }

            // Notifications first: no id, so they can't be confused with a response.
            if let Ok(note) = serde_json::from_str::<proto::Request>(trimmed)
                && note.is_notification()
            {
                continue;
            }

            let response: proto::Response = serde_json::from_str(trimmed).map_err(|e| {
                Failure::new(exit::FAILED, format!("malformed response: {e}: {trimmed}"))
            })?;
            if response.id.as_ref() == Some(&id) {
                return Ok(response);
            }
            // Someone else's reply on a shared connection; ignore.
        }
    }

    /// Check liveness before sending a command.
    fn hello(&mut self) -> Result<(), Failure> {
        self.hello_result().map(|_| ())
    }

    /// As [`Self::hello`], but returns what the daemon said about itself, which is what
    /// `version` and `health` report.
    fn hello_result(&mut self) -> Result<proto::HelloResult, Failure> {
        let response = self.call(&proto::Call::Hello(proto::HelloParams {
            api_version: proto::API_VERSION,
        }))?;
        if let Some(error) = response.error {
            // Passed through unadorned. This side cannot add a remedy the daemon does not
            // already know, and two remedies would disagree.
            return Err(Failure::new(exit::FAILED, error.message));
        }
        let hello: proto::HelloResult = response
            .result
            .and_then(|r| serde_json::from_value(r).ok())
            .ok_or_else(|| {
                Failure::new(
                    exit::FAILED,
                    "daemon answered hello in an unexpected shape".to_owned(),
                )
            })?;
        warn_once_about_skew(self.service, hello.api_version);
        Ok(hello)
    }
}

fn warn_once_about_skew(service: &str, theirs: u32) {
    use std::sync::atomic::{AtomicBool, Ordering};
    static SAID: AtomicBool = AtomicBool::new(false);

    if theirs == proto::API_VERSION || SAID.swap(true, Ordering::Relaxed) {
        return;
    }
    eprintln!(
        "warning: {service} speaks API v{theirs} and this robotctl speaks v{}, so they were not \
         built together. Carrying on — a call that cannot be served will name itself. \
         `/usr/local/bin/robotctl` follows the installed release: older than the daemon means this \
         is a copy from somewhere else, newer means the few seconds after an update.",
        proto::API_VERSION
    );
}

/// What one daemon reports about itself, or why it could not be asked.
#[derive(Debug, Clone, PartialEq, Eq, serde::Serialize)]
struct ServiceReport {
    name: &'static str,
    version: Option<String>,
    revision: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    error: Option<String>,
}

impl ServiceReport {
    fn failed(name: &'static str, why: String) -> Self {
        Self {
            name,
            version: None,
            revision: None,
            error: Some(why),
        }
    }
}

#[derive(Debug, serde::Serialize)]
struct VersionReport {
    robotctl: String,
    robotctl_revision: Option<String>,
    services: Vec<ServiceReport>,
    warnings: Vec<String>,
}

#[derive(Debug, serde::Serialize)]
struct HealthReport {
    #[serde(skip_serializing_if = "Option::is_none")]
    robot: Option<proto::HealthResult>,
    #[serde(skip_serializing_if = "Option::is_none")]
    robot_error: Option<String>,
    software: VersionReport,
    #[serde(skip_serializing_if = "Option::is_none")]
    camera: Option<proto::CameraStats>,
}

impl HealthReport {
    /// Is the robot working? `None` when `robotd` could not be asked.
    fn healthy(&self) -> Option<bool> {
        self.robot.as_ref().map(|r| r.healthy)
    }
}

fn run_health(robot_socket: &Path, json: bool) -> Result<(), Failure> {
    let mut report = HealthReport {
        robot: None,
        robot_error: None,
        software: collect_version_report(robot_socket),
        camera: proto::read_camera_stats(),
    };

    match Client::connect_to("robotd", robot_socket) {
        Err(failure) => report.robot_error = Some(failure.message),
        Ok(mut client) => match client.call(&proto::Call::RobotHealth) {
            Err(failure) => report.robot_error = Some(failure.message),
            Ok(response) => match response.result_as::<proto::HealthResult>() {
                Ok(health) => report.robot = Some(health),
                Err(e) => {
                    report.robot_error =
                        Some(format!("robotd answered robot.health unreadably: {e}"));
                }
            },
        },
    }

    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&report).unwrap_or_else(|_| "{}".to_owned())
        );
    } else {
        print!("{}", render_health(&report));
    }

    match report.healthy() {
        Some(true) => Ok(()),
        // REFUSED, not FAILED: the robot answered correctly and the answer was "no". That is a
        // verdict, not a malfunction, and a script should be able to tell them apart.
        Some(false) => Err(Failure::silent(exit::REFUSED)),
        // Nothing answered. Distinct again: there is no verdict to act on.
        None => Err(Failure::silent(exit::UNREACHABLE)),
    }
}

/// The report as a human reads it: the verdict first, then the evidence, then the software.
///
/// Pure, so the cases that matter are testable without a robot — and the cases that matter are
/// the missing ones, which a live test on a working robot never produces.
fn render_health(report: &HealthReport) -> String {
    use std::fmt::Write;
    let mut out = String::new();

    match (&report.robot, &report.robot_error) {
        (Some(health), _) => {
            let verdict = match (health.healthy, health.degraded) {
                (true, _) => "healthy".to_owned(),
                // "degraded" reads as what it is: this release is fine, this board cannot move.
                (false, true) => format!(
                    "degraded: {}",
                    health.reason.as_deref().unwrap_or("no reason given")
                ),
                (false, false) => format!(
                    "unhealthy: {}",
                    health.reason.as_deref().unwrap_or("no reason given")
                ),
            };
            let _ = writeln!(out, "robot     {verdict}");

            if let Some(l) = &health.control_loop {
                let _ = writeln!(
                    out,
                    "  {:<9} {} of {:.1} Hz · {} ticks · {} missed · last {} ms ago",
                    "loop",
                    // Unknown is not 0 Hz: for the first second there is no measurement, and
                    // printing one would describe a healthy robot as stopped.
                    match l.achieved_hz {
                        Some(hz) => format!("{hz:.1}"),
                        None => "not measured yet,".to_owned(),
                    },
                    l.target_hz,
                    l.ticks,
                    l.missed,
                    l.last_tick_age_ms
                );
            }

            let bus = match (health.bus.consecutive_errors, health.bus.startup_failures) {
                (0, 0) => "ok".to_owned(),
                (0, n) => format!("waiting for a robot to answer, {n} attempts"),
                (n, _) => format!("{n} consecutive read failures"),
            };
            let _ = writeln!(out, "  {:<9} {bus}", "bus");

            if let Some(imu) = &health.imu {
                // Ticks are what make a stale count mean anything: 9 of them is a healthy board
                // over 100k reads and a broken one over 20. Taken from the loop line above
                // rather than carried in `ImuHealth`, since it is the same number of reads.
                let ticks = health.control_loop.as_ref().map_or(0, |l| l.ticks);
                let stale = if imu.frozen() {
                    // The one case worth shouting about: the board answers, so the bus reports
                    // no error and `ready` stays true, while the orientation being fed to the
                    // policy has not changed in half a second.
                    format!(
                        ", orientation frozen — {} stale reads running",
                        imu.consecutive_stale_blocks
                    )
                } else {
                    match (imu.stale_blocks, ticks) {
                        (0, _) => String::new(),
                        // Reported as a rate, because the absolute count is the thing that read
                        // as an alarm on a robot that was fine. One in five figures is a board
                        // keeping its own clock; one in three reads is a board in trouble, and
                        // the ratio says which without needing a threshold here.
                        (n, ticks) if ticks > n => {
                            format!(", {n} stale reads — 1 in {}", ticks / n)
                        }
                        // No tick count to scale against, or more stale reads than ticks
                        // sampled. Say the number plainly rather than divide by it.
                        (n, _) => format!(", {n} stale reads"),
                    }
                };
                let _ = writeln!(
                    out,
                    "  {:<9} {}{stale}",
                    "imu",
                    if imu.ready { "ready" } else { "not ready" },
                );
            }

            // Silent when unknown rather than printing a zero: for the first second of uptime,
            // and on a robot whose bus cannot answer, there is genuinely no reading, and
            // "0.00 V" would read as a dead pack.
            if let Some(b) = &health.battery {
                let _ = writeln!(
                    out,
                    "  {:<9} {:.2} V ({:.0}%)",
                    "battery", b.volts, b.percent
                );
            }
            if let Some(m) = &health.motors {
                let _ = writeln!(
                    out,
                    "  {:<9} {:.0} °C max ({}) · {:.0} °C mean",
                    "motors", m.max_c, m.hottest, m.mean_c
                );
            }
            // Its own line, next to the motors rather than merged with them: hot servos and a
            // hot board are different faults with different fixes, and a reader scanning for
            // "what is too hot here" needs to see which.
            //
            // The clock joins the temperature on that line rather than taking one of its own,
            // because it is the *consequence* of it: 95 °C on its own reads as a warm robot,
            // and "95 °C, held at 408 of 1800 MHz" is why the duck is walking badly. Silent
            // while nothing is holding the clock down — an unthrottled board is every healthy
            // robot, and a clause it always wore is a clause nobody would read on the one that
            // is not.
            let temp = health.cpu_temp_c.map(|c| format!("{c:.0} °C"));
            let clock = health
                .cpu_throttle
                .filter(proto::CpuThrottle::throttled)
                .map(|t| {
                    format!(
                        "throttled to {} of {} MHz (level {} of {})",
                        t.khz / 1000,
                        t.max_khz / 1000,
                        t.level,
                        t.max_level
                    )
                });
            // Either half on its own, because either can be the one the kernel does not offer.
            let cpu: Vec<String> = [temp, clock].into_iter().flatten().collect();
            if !cpu.is_empty() {
                let _ = writeln!(out, "  {:<9} {}", "cpu", cpu.join(" · "));
            }
        }
        (None, Some(why)) => {
            // First line only: a multi-line message would break the column layout, and the
            // rest of it is the `systemctl status` hint the connect error already carries.
            let brief = why.lines().next().unwrap_or("unavailable");
            let _ = writeln!(out, "robot     unavailable — {brief}");
        }
        (None, None) => {
            let _ = writeln!(out, "robot     unavailable");
        }
    }

    // Between the robot verdict and the software block, because it is a fact about the hardware
    // rather than about which release is installed. Omitted entirely when `mediad` has published
    // nothing — "camera unknown" on a board with no camera is noise, and a `mediad` that is not
    // running is already a line in the units block.
    if let Some(camera) = &report.camera {
        let rate = if camera.fps >= f64::from(camera.target_fps) * 0.9 {
            format!("{:.1} fps", camera.fps)
        } else {
            // The target is only shown when it is being missed, which is when it matters.
            format!("{:.1} fps (target {})", camera.fps, camera.target_fps)
        };
        let dropped = match camera.dropped {
            0 => String::new(),
            n => format!(", {n} dropped"),
        };
        let watching = match camera.consumers {
            0 => "no viewer".to_owned(),
            1 => "1 viewer".to_owned(),
            n => format!("{n} viewers"),
        };
        let _ = writeln!(
            out,
            "camera    {rate}, {}x{} {}{dropped} — {watching}",
            camera.width, camera.height, camera.format
        );
    }

    out.push_str("\nsoftware\n");
    out.push_str(&render_version(&report.software));
    out
}

fn run_version(robot_socket: &Path, json: bool) -> Result<(), Failure> {
    let report = collect_version_report(robot_socket);

    if json {
        println!(
            "{}",
            serde_json::to_string_pretty(&report).unwrap_or_default()
        );
    } else {
        print!("{}", render_version(&report));
    }
    Ok(())
}

fn collect_version_report(robot_socket: &Path) -> VersionReport {
    let build = proto::build_info!();
    let mut report = VersionReport {
        robotctl: build.version.to_owned(),
        robotctl_revision: build.revision.map(str::to_owned),
        services: Vec::new(),
        warnings: Vec::new(),
    };
    match Client::connect_to("robotd", robot_socket) {
        Err(failure) => report
            .services
            .push(ServiceReport::failed("robotd", failure.message)),
        Ok(mut client) => match client.hello_result() {
            Ok(hello) => report.services.push(ServiceReport {
                name: "robotd",
                version: hello.daemon_version.map(|v| v.to_string()),
                revision: hello.revision,
                error: None,
            }),
            Err(failure) => report
                .services
                .push(ServiceReport::failed("robotd", failure.message)),
        },
    }

    for name in ["padd", "tofd", "mediad", "webpadd"] {
        if let Some(identity) = proto::read_identity(name)
            && identity.service == name
            && std::fs::read_to_string(format!("/proc/{}/comm", identity.pid))
                .is_ok_and(|comm| comm.trim_end() == name)
        {
            report.services.push(ServiceReport {
                name,
                version: Some(identity.version),
                revision: identity.revision,
                error: None,
            });
        }
    }
    for service in &report.services {
        if let Some(error) = &service.error {
            report.warnings.push(error.clone());
        }
    }
    report
}

fn short_revision(revision: &str) -> &str {
    revision.get(..7).unwrap_or(revision)
}

fn render_version(report: &VersionReport) -> String {
    use std::fmt::Write;
    let mut out = String::new();

    let rev = |r: &Option<String>| match r {
        Some(rev) => format!("rev {}", short_revision(rev)),
        None => "rev unknown".to_owned(),
    };

    let _ = writeln!(
        out,
        "robotctl   {}  {}",
        report.robotctl,
        rev(&report.robotctl_revision)
    );

    let _ = writeln!(out, "\nrunning");
    for service in &report.services {
        match &service.error {
            Some(why) => {
                // First line only: the full text goes in the warnings block, and a
                // multi-line message here would break the column layout.
                let brief = why.lines().next().unwrap_or("unavailable");
                let _ = writeln!(out, "  {:<10} unavailable — {brief}", service.name);
            }
            None => {
                let _ = writeln!(
                    out,
                    "  {:<10} {:<8} {}",
                    service.name,
                    service.version.as_deref().unwrap_or("unknown"),
                    rev(&service.revision)
                );
            }
        }
    }
    for warning in &report.warnings {
        let _ = writeln!(out, "\n! {warning}");
    }

    out
}

/// An error carrying the exit code it should produce.
struct Failure {
    code: u8,
    message: String,
}

impl Failure {
    fn new(code: u8, message: String) -> Self {
        Self { code, message }
    }

    /// An exit code with nothing to say.
    ///
    /// For a command that has already printed its own answer on stdout and only needs the
    /// status to be non-zero — `robotctl health` on an unhealthy robot has reported the
    /// reason already, and repeating it as `error: ...` on stderr would read as though
    /// something had gone wrong with the command rather than with the robot.
    fn silent(code: u8) -> Self {
        Self {
            code,
            message: String::new(),
        }
    }

    /// Map a daemon error code to a CLI exit code, preserving the distinctions that
    /// let scripts branch: retry on BUSY, "correctly rejected" on REFUSED.
    fn from_rpc(error: proto::Error) -> Self {
        use proto::code;
        let exit = match error.code {
            code::BUSY => exit::BUSY,
            code::INCOMPATIBLE => exit::REFUSED,
            code::PERMISSION_DENIED => exit::DENIED,
            code::PROTOCOL_MISMATCH => exit::USAGE,
            _ => exit::FAILED,
        };
        Self::new(exit, error.message)
    }
}

fn result_of(response: proto::Response) -> Result<serde_json::Value, Failure> {
    if let Some(error) = response.error {
        return Err(Failure::from_rpc(error));
    }
    Ok(response.result.unwrap_or(serde_json::Value::Null))
}

/// Power to the joints, through `robotd`.
fn run_robot(socket: &Path, command: RobotCommand) -> Result<(), Failure> {
    // Asked before connecting, so a robot is not dropped by a command the operator then aborts.
    // same shape as a power confirmation, and for a more immediate reason: this one takes effect in
    // milliseconds and the robot is standing.
    if let RobotCommand::Relax { yes: false, .. } = &command {
        return Err(Failure::new(
            exit::USAGE,
            "this cuts power to the joints and the robot will collapse. Re-run with --yes if              that is what you want."
                .to_owned(),
        ));
    }

    let mut client = Client::connect_to("robotd", socket)?;
    client.hello()?;

    let (call, json) = match &command {
        RobotCommand::Init { json } => (proto::Call::RobotInit, *json),
        RobotCommand::Relax { json, .. } => (proto::Call::RobotRelax, *json),
        RobotCommand::Enable { off, toggle, json } => (
            proto::Call::RobotEnable(proto::EnableParams {
                on: !*off,
                toggle: *toggle,
            }),
            *json,
        ),
        RobotCommand::RebootMotors { ids, json } => (
            proto::Call::RobotRebootMotors(proto::RebootMotorsParams { ids: ids.clone() }),
            *json,
        ),
        RobotCommand::Do { skill, json } => (
            proto::Call::RobotDo(proto::DoParams {
                skill: skill.clone(),
            }),
            *json,
        ),
        RobotCommand::Mode { json } => (proto::Call::RobotMode, *json),
        RobotCommand::Look {
            x,
            y,
            z,
            neck_pitch,
            json,
        } => (
            proto::Call::RobotLook(proto::LookParams {
                x: *x,
                y: *y,
                z: *z,
                neck_pitch: *neck_pitch,
            }),
            *json,
        ),
    };

    let result = result_of(client.call(&call)?)?;
    if json {
        println!("{}", compact(&result));
    }

    match &command {
        RobotCommand::Mode { .. } => {
            if !json {
                let mode: proto::ModeResult = decode(&result)?;
                println!("{}", mode.mode);
            }
            return Ok(());
        }
        RobotCommand::Look { .. } => {
            if !json {
                let look: proto::LookResult = decode(&result)?;
                println!(
                    "head → neck_pitch {:+.2}  head_pitch {:+.2}  head_yaw {:+.2}  head_roll {:+.2} rad{}",
                    look.head.neck_pitch,
                    look.head.head_pitch,
                    look.head.head_yaw,
                    look.head.head_roll,
                    if look.clamped {
                        "\nout of reach — this is the closest the head can look"
                    } else {
                        ""
                    }
                );
            }
            return Ok(());
        }
        _ => {}
    }

    // An intent is a successful call that may report a refusal, and the exit code has to tell them
    // apart: a fallen robot refusing to stand up is not the same as a robot that could not be asked.
    let outcome: proto::IntentResult = decode(&result)?;
    if !outcome.accepted {
        let reason = outcome
            .reason
            .unwrap_or_else(|| "the robot refused".to_owned());
        return Err(Failure::new(exit::REFUSED, reason));
    }
    if json {
        return Ok(());
    }
    match command {
        RobotCommand::Init { .. } => println!("standing up — about two seconds to the home pose"),
        RobotCommand::Relax { .. } => println!("torque off"),
        // The daemon's own `reason` names the state it ended in, which is the only trustworthy
        // answer for a toggle — the client cannot know which way it went.
        RobotCommand::Enable { .. } => println!(
            "{}",
            outcome
                .reason
                .as_deref()
                .unwrap_or("the policy has the robot")
        ),
        RobotCommand::RebootMotors { ids, .. } if ids.is_empty() => {
            println!("rebooting every servo, torque off — then `robot init` or Start")
        }
        RobotCommand::RebootMotors { ids, .. } => {
            println!("rebooting servos {ids:?}, torque off — then `robot init` or Start")
        }
        RobotCommand::Do { skill, .. } => println!("{skill:?} queued"),
        RobotCommand::Mode { .. } | RobotCommand::Look { .. } => unreachable!("answered above"),
    }
    Ok(())
}

/// The daemon accepts a load and answers immediately; the swap happens at the home pose, after
/// the joints have ramped there. Generous, because the alternative is a command that reports a
/// timeout on a robot that was merely taking its time standing up.
const POLICY_SWAP_TIMEOUT: Duration = Duration::from_secs(20);
const POLICY_POLL: Duration = Duration::from_millis(250);

/// Turn a slot name from the command line into a [`Slot`], refusing with the list of real ones.
fn slot_of(name: &str) -> Result<Slot, Failure> {
    Slot::parse(name).ok_or_else(|| {
        Failure::new(
            exit::USAGE,
            format!(
                "no policy slot named {name:?}; expected one of {}",
                Slot::names()
            ),
        )
    })
}

/// The registry entry for a slot's config key.
///
/// It cannot be missing — `robotd_params` has a test asserting every slot is a key — but going
/// through the registry rather than formatting a key string is what makes that test load-bearing
/// here too.
/// Fail before the robot changes anything, when config could not be recorded anyway.
///
/// The daemon call needs only the socket's group; writing `/etc/robot/robotd.toml` needs root.
/// Without this check a non-root `policy load` would swap the running policy and *then* fail to
/// record it, leaving a robot running something its own config does not name — which comes back
/// at the next reboot as a surprise instead of as the error it was.
///
/// The probe is the write `save` actually performs: create the staged file beside the target,
/// which is what both the rename and the create need permission for.
fn ensure_recordable(config: &Path) -> Result<(), Failure> {
    let staged = config.with_extension("toml.new");
    match std::fs::File::create(&staged) {
        Ok(_) => {
            let _ = std::fs::remove_file(&staged);
            Ok(())
        }
        Err(e) => Err(Failure::new(
            exit::DENIED,
            format!(
                "cannot write {}: {e}\ntry sudo — a policy change has to be recorded, \
                 not just made",
                config.display()
            ),
        )),
    }
}

/// Has the loop made the change yet?
///
/// `None` while it is still coming, `Some(Err)` when the load failed at the home pose and the
/// robot kept the policy it had. The daemon validated the file before accepting, so this second
/// outcome is rare — the file changed underneath, or the runtime went away — but it is the one a
/// caller must not be left guessing about.
fn swap_settled(
    policies: &proto::PoliciesResult,
    slots: &[Slot],
    path: Option<&Path>,
) -> Option<Result<(), String>> {
    // A whole-robot reset names no slot, so a failure has nowhere per-slot to appear. Without
    // this the command polls until it times out and reports nothing at all, which reads as a
    // slow robot rather than a change that did not take.
    if let Some(error) = &policies.change_error {
        return Some(Err(error.clone()));
    }
    for slot in slots {
        let Some(state) = policies.slots.iter().find(|s| s.slot == slot.as_str()) else {
            return Some(Err(format!("{slot} is not a slot this robot reports")));
        };
        if let Some(error) = &state.error {
            return Some(Err(error.clone()));
        }
        if !slot_holds(state, path) {
            return None;
        }
    }
    Some(Ok(()))
}

/// Is this one slot already what the request asks for?
///
/// The per-slot half of [`swap_settled`], and also what decides *which slots a command actually
/// changed* — the two have to be the same question, or a reset would wait on one set of slots and
/// report a different one.
fn slot_holds(state: &proto::PolicySlot, path: Option<&Path>) -> bool {
    match path {
        // A disabled slot reports no path at all, the same as one this robot never had — the
        // difference is that config says so, which `overridden` is what carries.
        Some(path) if robotd_params::is_none_sentinel(path) => {
            state.path.is_none() && state.overridden
        }
        Some(path) => state.path.as_deref() == Some(&*path.display().to_string()),
        None => !state.overridden,
    }
}

/// Which of these slots the request would actually change.
///
/// `robotctl policy reset` asks about all slots and typically changes one; reporting all slots as
/// reset was untrue and read as though six other slots had been altered.
///
/// A slot carrying an error counts as changing whatever its path says. It has fallen back, so it
/// reads as not-overridden and running the default — indistinguishable from a slot nobody touched
/// — and resetting it is real work, because that is what clears the error.
fn slots_the_request_changes(
    policies: &proto::PoliciesResult,
    slots: &[Slot],
    path: Option<&Path>,
) -> Vec<Slot> {
    slots
        .iter()
        .copied()
        .filter(|slot| {
            policies
                .slots
                .iter()
                .find(|s| s.slot == slot.as_str())
                .is_none_or(|state| state.error.is_some() || !slot_holds(state, path))
        })
        .collect()
}

/// `robotctl policy` — which `.onnx` runs in which slot.
///
/// Two halves, and both have to happen for the command to mean what it says. The daemon is asked
/// first, because it is the half that can say no: it opens the file and checks
/// `obs[1,61] -> actions[1,14]` before accepting, so a policy that cannot run is refused here
/// rather than written into config and discovered at the next boot. Config is written second, so
/// the choice survives a reboot — which is the whole reason this is not a flag on `robotd`.
///
/// Then it waits. The swap happens at the home pose seconds later, and a command that returned
/// the moment the request was accepted would report success for a load that had not happened yet.
fn run_policy(robot_socket: &Path, config: &Path, command: PolicyCommand) -> Result<(), Failure> {
    if matches!(
        command,
        PolicyCommand::Add { .. } | PolicyCommand::Remove { .. }
    ) {
        return run_policy_skill(robot_socket, config, &command);
    }
    let mut client = Client::connect_to("robotd", robot_socket)?;
    client.hello()?;

    let (slots, path, json) = match &command {
        PolicyCommand::List { json } => {
            let result = result_of(client.call(&proto::Call::RobotPolicies)?)?;
            // **The skill table is the other half of "what is this robot running".** Two calls
            // because they are two questions — a slot is what runs by default, a skill is what
            // runs when asked — and for a long time this command answered only the first, so a
            // skill somebody had just added was invisible in the command they would look in.
            //
            // A robot too old to know the method is not a failure here: the slots are still the
            // answer to most of the question, and refusing to print them would be worse.
            let skills: Option<proto::SkillsResult> = client
                .call(&proto::Call::RobotSkills)
                .ok()
                .and_then(|r| result_of(r).ok())
                .and_then(|r| decode(&r).ok());

            if *json {
                println!(
                    "{}",
                    compact(&serde_json::json!({ "policies": result, "skills": skills }))
                );
                return Ok(());
            }

            let policies: proto::PoliciesResult = decode(&result)?;
            print!("{}", render_policies(&policies, skills.as_ref()));
            return Ok(());
        }
        PolicyCommand::Load { slot, source, json } => {
            let slot = slot_of(slot)?;
            let path = local_policy_path(source)?;
            (vec![slot], Some(path), *json)
        }
        PolicyCommand::Reset { slot, json } => {
            let slots = match slot {
                Some(name) => vec![slot_of(name)?],
                None => Slot::ALL.to_vec(),
            };
            (slots, None, *json)
        }

        PolicyCommand::Add { .. } | PolicyCommand::Remove { .. } => unreachable!(),
    };

    // What the robot runs now, so the report at the end can name the slots this command actually
    // changed rather than every slot it asked about.
    let before: proto::PoliciesResult =
        decode(&result_of(client.call(&proto::Call::RobotPolicies)?)?)?;
    let changing = slots_the_request_changes(&before, &slots, path.as_deref());

    let requested = proto::LoadPolicyParams {
        // One slot names itself; a whole reset names none, which is how the daemon tells "put
        // this slot back" from "put everything back".
        slot: (slots.len() == 1).then(|| slots[0].as_str().to_owned()),
        path: path.as_ref().map(|p| p.display().to_string()),
    };
    let accepted: proto::IntentResult = decode(&result_of(
        client.call(&proto::Call::RobotLoadPolicy(requested))?,
    )?)?;
    if !accepted.accepted {
        return Err(Failure::new(
            exit::REFUSED,
            accepted
                .reason
                .unwrap_or_else(|| "the robot refused, without saying why".to_owned()),
        ));
    }

    // An acceptance carrying a reason is one that queued no work: the robot is already in the
    // state asked for. Waiting would be waiting for a change that is not coming. The daemon
    // recorded it either way — a key edited by hand and never restarted into leaves the file
    // saying something the robot is not doing, and this is the command that reconciles them —
    // and says so in the reason when that is what happened.
    if let Some(already) = accepted.reason {
        if json {
            let policies = result_of(client.call(&proto::Call::RobotPolicies)?)?;
            println!("{}", compact(&policies));
        } else {
            println!("{already}");
        }
        return Ok(());
    }

    let deadline = Instant::now() + POLICY_SWAP_TIMEOUT;
    let outcome = loop {
        let policies: proto::PoliciesResult =
            decode(&result_of(client.call(&proto::Call::RobotPolicies)?)?)?;
        if let Some(outcome) = swap_settled(&policies, &slots, path.as_deref()) {
            break Some((outcome, policies));
        }
        if Instant::now() >= deadline {
            break None;
        }
        std::thread::sleep(POLICY_POLL);
    };

    match outcome {
        Some((Ok(()), policies)) => {
            if json {
                println!("{}", compact(&policies));
            } else {
                // `changing`, not `slots`: a whole-robot reset asks about every slot but often changes only one.
                for slot in &changing {
                    match path.as_deref() {
                        Some(path) if robotd_params::is_none_sentinel(path) => {
                            println!("{slot} is switched off");
                        }
                        Some(path) => println!("{slot} is now running {}", path.display()),
                        None => println!("{slot} is back to this robot's own policy"),
                    }
                }
                let untouched = slots.len() - changing.len();
                if untouched > 0 {
                    let plural = if untouched == 1 { "slot" } else { "slots" };
                    println!("(the other {untouched} {plural} needed nothing)");
                }
                // Only for a load. Nothing was "kept" by a reset — the override was removed —
                // and telling somebody who just ran `reset` that `reset` undoes it is circular.
                if path.is_some() {
                    let slot = changing.first().map_or(String::new(), |s| format!(" {s}"));
                    println!(
                        "(kept in {}; `robotctl policy reset{slot}` undoes it)",
                        config.display()
                    );
                }
            }
            Ok(())
        }
        // The daemon took the file and then could not load it. Config still names it, which is
        // deliberate: the robot says so at every boot until somebody resets the slot, rather than
        // quietly editing a file the operator wrote.
        Some((Err(reason), _)) => Err(Failure::new(
            exit::FAILED,
            format!(
                "the robot kept the policy it was running: {reason}\n\
                 config still names the file — `robotctl policy reset` to undo"
            ),
        )),
        None => Err(Failure::new(
            exit::FAILED,
            format!(
                "the robot accepted the change but had not made it after {}s — \
                 `robotctl policy list` will say whether it has since",
                POLICY_SWAP_TIMEOUT.as_secs()
            ),
        )),
    }
}

fn local_policy_path(source: &str) -> Result<PathBuf, Failure> {
    let path = Path::new(source);
    if robotd_params::is_none_sentinel(path) {
        return Ok(path.to_owned());
    }
    let path = path
        .canonicalize()
        .map_err(|e| Failure::new(exit::USAGE, format!("{source}: {e}")))?;
    if !path.is_file() {
        return Err(Failure::new(
            exit::USAGE,
            format!("{} is not a policy file", path.display()),
        ));
    }
    Ok(path)
}

fn twist_of(spec: &str) -> Result<[f64; 3], Failure> {
    let parts: Vec<&str> = spec.split(',').map(str::trim).collect();
    let mut twist = [0.0; 3];
    if parts.len() != 3 {
        return Err(Failure::new(
            exit::USAGE,
            format!("{spec:?} is not three comma-separated numbers"),
        ));
    }
    for (slot, part) in twist.iter_mut().zip(parts) {
        *slot = part
            .parse()
            .map_err(|_| Failure::new(exit::USAGE, format!("{part:?} is not a number")))?;
    }
    Ok(twist)
}

fn run_policy_skill(
    robot_socket: &Path,
    config: &Path,
    command: &PolicyCommand,
) -> Result<(), Failure> {
    if let PolicyCommand::Remove { name, json } = command {
        ensure_recordable(config)?;
        let removed = robotd_params::edit::remove_skill(config, name)
            .map_err(|e| Failure::new(exit::FAILED, e))?;
        if *json {
            println!("{}", compact(&serde_json::json!({ "removed": removed })));
        } else if removed {
            println!("{name} removed");
            report_reload(robot_socket);
        } else {
            println!("no skill named {name:?} in {}", config.display());
        }
        return Ok(());
    }

    let PolicyCommand::Add {
        name,
        source,
        hold,
        unwind,
        command: command_spec,
        unwind_command,
        json,
    } = command
    else {
        unreachable!("only add and remove reach here");
    };

    ensure_recordable(config)?;
    let path = Some(local_policy_path(source)?);
    let duration = hold
        .filter(|seconds| seconds.is_finite() && *seconds > 0.0)
        .ok_or_else(|| {
            Failure::new(
                exit::USAGE,
                "--hold must be a positive duration in seconds".into(),
            )
        })?;
    let skill = robotd_params::SkillDef {
        name: name.clone(),
        path,
        duration,
        sound: None,
        chain: false,
        command: command_spec
            .as_deref()
            .map(twist_of)
            .transpose()?
            .unwrap_or_default(),

        unwind: unwind_command
            .as_deref()
            .map(twist_of)
            .transpose()?
            .unwrap_or_default(),
        unwind_s: unwind.unwrap_or(0.0),
        params: Default::default(),
    };

    robotd_params::edit::set_skill(config, &skill).map_err(|e| Failure::new(exit::FAILED, e))?;

    if *json {
        println!("{}", compact(&serde_json::json!({ "added": name })));
        return Ok(());
    }
    println!("{name} added, {duration}s");
    if skill.unwind_s > 0.0 {
        println!(
            "  then {}s coming back before the gait takes over",
            skill.unwind_s
        );
    }
    report_reload(robot_socket);
    println!("  `robotctl robot do {name}` runs it, once the policy is driving");
    Ok(())
}

/// Ask `robotd` to re-read `[policy]`, and say whether it took it.
///
/// `false` is a running daemon that declined — policies are off on this robot, which is the one
/// thing in that section a reload cannot change — and an `Err` is one that could not be reached
/// at all. Neither is a failure worth an exit code: the config is written either way, and the
/// next start picks it up. Shared with `configure`, which offers this instead of a restart for
/// the same keys.
pub(crate) fn reload_policies(robot_socket: &Path) -> Result<bool, String> {
    (|| -> Result<bool, Failure> {
        let mut client = Client::connect_to("robotd", robot_socket)?;
        client.hello()?;
        let result: proto::IntentResult =
            decode(&result_of(client.call(&proto::Call::RobotReloadPolicies)?)?)?;
        Ok(result.accepted)
    })()
    .map_err(|e| e.message)
}

/// Tell `robotd` to re-read its skills, and say whether it did.
///
/// A skill written into config is not one the robot has until the loop resolves it again, and
/// telling somebody to restart the daemon for that would be a poor answer to "I added a skill" —
/// the whole point of the command is that trying one is cheap. An unreachable robot is not a
/// failure here: the config is written either way, and the next start picks it up.
fn report_reload(robot_socket: &Path) {
    match reload_policies(robot_socket) {
        Ok(true) => println!("  the robot is re-reading its skills"),
        Ok(false) | Err(_) => {
            println!("  robotd did not pick it up — it will at the next start");
        }
    }
}

fn render_policies(
    policies: &proto::PoliciesResult,
    skills: Option<&proto::SkillsResult>,
) -> String {
    use std::fmt::Write as _;

    let mut out = String::new();
    let _ = writeln!(out, "mode: {}", policies.mode);
    if !policies.enabled {
        let _ = writeln!(
            out,
            "policies are OFF ([policy] enabled = false) — the loop runs and holds its pose.\n\
             What follows is what would load."
        );
    }
    // Above the table, because it is about the whole robot rather than a row of it: the last
    // reload or reset did not build, and what is listed below is what kept running instead.
    if let Some(error) = &policies.change_error {
        let _ = writeln!(out, "the last policy change did not take: {error}");
    }

    let width = policies
        .slots
        .iter()
        .map(|s| s.slot.len())
        .max()
        .unwrap_or(4)
        .max(4);
    let _ = writeln!(out, "\n   {:width$}  {:9}  POLICY", "SLOT", "ORIGIN");
    for slot in &policies.slots {
        // An empty slot and an explicitly disabled slot both have no path.
        let shortened = slot.path.as_deref().map(shorten_policy_path);
        let (origin, what) = match (shortened.as_deref(), slot.overridden) {
            (Some(path), _) => (slot.origin.as_deref().unwrap_or("-"), path),
            (None, true) => ("off", "switched off"),
            (None, false) => ("-", "(none)"),
        };
        // A bullet on every row config has an opinion about, so "what have I changed" is
        // answerable at a glance rather than by remembering.
        let mark = if slot.overridden { "*" } else { " " };
        let _ = writeln!(out, " {mark} {:width$}  {origin:9}  {what}", slot.slot);
    }

    let changed = policies.slots.iter().filter(|s| s.overridden).count();
    if changed > 0 {
        let plural = if changed == 1 { "slot" } else { "slots" };
        let _ = writeln!(
            out,
            "\n* {changed} {plural} set by config rather than this robot's own — \
             `sudo robotctl policy reset` returns them all."
        );
    }

    let mut notes = policies
        .slots
        .iter()
        .filter(|s| s.error.is_some())
        .peekable();
    if notes.peek().is_some() {
        let _ = writeln!(out);
        for slot in notes {
            let _ = writeln!(
                out,
                "{}: running the default — {}",
                slot.slot,
                slot.error.as_deref().unwrap_or("")
            );
        }
        let _ = writeln!(
            out,
            "`robotctl policy reset <slot>` clears the override that will not load."
        );
    }

    if let Some(skills) = skills {
        let _ = write!(out, "{}", render_skills(skills));
    }
    out
}

/// The skill table: what this robot answers to, and how long each one runs.
///
/// Separate from the slots above because they are different things — a slot is what runs by
/// default and a skill is what runs when asked — but in the same output, because "what is this
/// robot running" is one question to whoever typed it.
fn render_skills(skills: &proto::SkillsResult) -> String {
    use std::fmt::Write as _;
    let mut out = String::new();

    if skills.skills.is_empty() && skills.built_in.is_empty() {
        let _ = writeln!(
            out,
            "\nno skills — `robotctl robot do` has nothing to ask for"
        );
        return out;
    }

    let width = skills
        .skills
        .iter()
        .map(|s| s.name.len())
        .chain(skills.built_in.iter().map(String::len))
        .max()
        .unwrap_or(4)
        .max(5);

    let _ = writeln!(out, "\n   {:width$}  {:>8}  POLICY", "SKILL", "RUNS FOR");
    for skill in &skills.skills {
        let mark = if skill.overridden { "*" } else { " " };
        // `0.5 s` rather than `0.500 s`: these are hand-chosen numbers, and three decimals
        // suggests a precision nobody tuned to.
        let runs = skill
            .duration
            .map(|d| format!("{d} s"))
            .unwrap_or_else(|| "—".to_owned());
        // The file rather than the whole path where it is one of ours: seven identical
        // directory prefixes are seven lines of noise around the part that differs.
        let what = skill
            .path
            .as_deref()
            .map(shorten_policy_path)
            .unwrap_or_else(|| format!("{}.onnx (this robot\'s own)", skill.name));
        let _ = writeln!(out, " {mark} {:width$}  {runs:>8}  {what}", skill.name);
    }
    for name in &skills.built_in {
        let _ = writeln!(
            out,
            "   {:width$}  {:>8}  driven by the robot itself",
            name, "—"
        );
    }

    let configured = skills.skills.iter().filter(|s| s.overridden).count();
    if configured > 0 {
        let _ = writeln!(
            out,
            "\n* {configured} from config. `robotctl policy remove <skill>` puts one back."
        );
    }
    out
}

/// Keep the path relative to its policy library when the origin is already displayed.
fn shorten_policy_path(path: &str) -> String {
    for root in [robotd_params::POLICY_DIR, robotd_params::POLICY_LIBRARY] {
        if let Some(rest) = path.strip_prefix(&format!("{root}/")) {
            return rest.to_owned();
        }
    }
    path.to_owned()
}

/// `robotctl pad bindings` / `bind` — what each one-shot button runs.
///
/// The config half of the pad. Reads the same `robotd.toml` `padd` does, and writes it through
/// the editor `configure` uses, so comments survive and nothing is written the daemon would
/// refuse to start on.
///
/// The skill name is checked against what the robot actually reports rather than against a list
/// compiled in here — the whole point of skills being config is that which ones exist is the
/// robot's to know. A robot that cannot be reached is not a refusal: the binding is a config
/// edit and is valid whether or not anything is running, and a warning says the name went
/// unchecked.
fn run_pad_bindings(
    robot_socket: &Path,
    config: &Path,
    command: PadCommand,
) -> Result<(), Failure> {
    let bindings = configure::pad_bindings(config).map_err(|e| Failure::new(exit::FAILED, e))?;

    if let PadCommand::Bindings { json } = command {
        if json {
            let map: std::collections::BTreeMap<&str, &str> = robotd_params::PadParams::BUTTONS
                .iter()
                .map(|b| (*b, bindings.skill(b).unwrap_or_default()))
                .collect();
            println!("{}", compact(&map));
            return Ok(());
        }
        // What the robot has, so a binding naming something it does not can be marked rather
        // than merely listed. Absent when the robot is down, which is not this command's problem.
        let known = robot_skills(robot_socket);
        for button in robotd_params::PadParams::BUTTONS {
            let skill = bindings.skill(button).unwrap_or_default();
            let note = match (&known, skill) {
                (_, "") => "  (nothing)",
                (Some(known), s) if !known.iter().any(|k| k == s) => {
                    "  — this robot has no such skill"
                }
                _ => "",
            };
            println!("{button:10}  {skill}{note}");
        }
        if known.is_some() {
            println!(
                "\n`robotctl pad bind <button> <skill>` changes one; padd picks it up within a second."
            );
        } else {
            println!("\nrobotd is not answering, so the names above were not checked against it.");
        }
        return Ok(());
    }

    if let PadCommand::Reset { button, json } = command {
        let buttons: Vec<&str> = match &button {
            Some(name) if bindings.skill(name).is_none() => {
                return Err(Failure::new(
                    exit::USAGE,
                    format!(
                        "no bindable button called {name:?}; expected one of {}",
                        robotd_params::PadParams::names()
                    ),
                ));
            }
            Some(name) => vec![name.as_str()],
            None => robotd_params::PadParams::BUTTONS.to_vec(),
        };

        let defaults = robotd_params::PadParams::default();
        // Only the ones that are not already the default, so "reset" on an untouched robot says
        // so rather than reporting five changes it did not make.
        let changing: Vec<&str> = buttons
            .iter()
            .copied()
            .filter(|b| bindings.skill(b) != defaults.skill(b))
            .collect();

        if changing.is_empty() {
            if json {
                println!("{}", compact(&serde_json::json!({ "reset": [] })));
            } else {
                println!("already the default");
            }
            return Ok(());
        }

        ensure_recordable(config)?;
        for name in &changing {
            let default = defaults.skill(name).unwrap_or_default();
            configure::bind_pad(config, name, default)
                .map_err(|e| Failure::new(exit::FAILED, e))?;
        }
        if json {
            println!("{}", compact(&serde_json::json!({ "reset": changing })));
            return Ok(());
        }
        for name in &changing {
            println!("{name} runs {}", defaults.skill(name).unwrap_or_default());
        }
        println!("  padd picks this up within a second");
        return Ok(());
    }

    let PadCommand::Bind {
        button,
        skill,
        json,
    } = command
    else {
        unreachable!("only bindings, bind and reset reach here");
    };

    if bindings.skill(&button).is_none() {
        return Err(Failure::new(
            exit::USAGE,
            format!(
                "no bindable button called {button:?}; expected one of {}",
                robotd_params::PadParams::names()
            ),
        ));
    }

    // Checked against the robot, not against anything here. An unknown name would otherwise
    // become a button that does nothing, discovered by pressing it.
    if !skill.is_empty()
        && let Some(known) = robot_skills(robot_socket)
        && !known.contains(&skill)
    {
        return Err(Failure::new(
            exit::USAGE,
            format!(
                "this robot has no skill called {skill:?} — it has {}",
                if known.is_empty() {
                    "none".to_owned()
                } else {
                    known.join(", ")
                }
            ),
        ));
    }

    ensure_recordable(config)?;
    configure::bind_pad(config, &button, &skill).map_err(|e| Failure::new(exit::FAILED, e))?;

    if json {
        println!(
            "{}",
            compact(&serde_json::json!({ "button": button, "skill": skill }))
        );
        return Ok(());
    }
    if skill.is_empty() {
        println!("{button} does nothing now");
    } else {
        println!("{button} runs {skill}");
    }
    println!("  padd picks this up within a second");
    Ok(())
}

/// The one-shot skills the robot says it has, or `None` if it is not answering.
///
/// From `robot.subscribe`'s acknowledgement, which is where a client learns what a robot can do
/// now that the set is config rather than five compiled-in names.
fn robot_skills(robot_socket: &Path) -> Option<Vec<String>> {
    let mut client = Client::connect_to("robotd", robot_socket).ok()?;
    client.hello().ok()?;
    let result = client
        .call(&proto::Call::RobotSubscribe(proto::SubscribeParams {
            hz: Some(1),
            ..Default::default()
        }))
        .ok()?;
    let ack: proto::SubscribeResult = result.result_as().ok()?;
    Some(ack.skills)
}

/// Decode a result, naming the disagreement rather than reporting a serde error.
///
/// A shape mismatch here means `robotctl` and the daemon were built from different revisions,
/// which the `hello` handshake is meant to catch — so if it happens, saying so is far more use
/// than "missing field `state`".
fn decode<T: for<'de> serde::Deserialize<'de>>(value: &serde_json::Value) -> Result<T, Failure> {
    serde_json::from_value(value.clone()).map_err(|e| {
        Failure::new(
            exit::FAILED,
            format!(
                "cannot read the daemon's answer ({e}). Are robotctl and robotd the same build?"
            ),
        )
    })
}

fn restore_sigpipe() {
    // Safety: setting a signal disposition to the default is always valid, and this
    // runs before any threads exist.
    unsafe {
        libc::signal(libc::SIGPIPE, libc::SIG_DFL);
    }
}

fn main() -> ExitCode {
    restore_sigpipe();
    let cli = Cli::parse();
    match run(cli) {
        Ok(()) => ExitCode::from(exit::OK),
        Err(failure) => {
            if !failure.message.is_empty() {
                eprintln!("error: {}", failure.message);
            }
            ExitCode::from(failure.code)
        }
    }
}

fn run(cli: Cli) -> Result<(), Failure> {
    match cli.namespace {
        Namespace::Frame { output } => frame::run(&cli.media_socket, &output),
        Namespace::Health { json } => run_health(&cli.robot_socket, json),
        Namespace::Legcal { recording } => legcal::run(&recording).map_err(|e| Failure::new(exit::FAILED, e)),
        Namespace::Version { json } => run_version(&cli.robot_socket, json),
        Namespace::Monitor { hz, json } => monitor::run(
            &cli.robot_socket,
            &cli.pad_socket,
            &cli.tof_socket,
            &cli.media_socket,
            hz,
            json,
        ),
        Namespace::Completions { shell } => {
            clap_complete::generate(
                shell,
                &mut Cli::command(),
                "robotctl",
                &mut std::io::stdout(),
            );
            Ok(())
        }
        Namespace::Pad { command } => run_pad_bindings(&cli.robot_socket, &cli.pad_config, command),
        Namespace::Policy { command, file } => run_policy(&cli.robot_socket, &file, command),
        Namespace::Robot { command } => run_robot(&cli.robot_socket, command),
        Namespace::Quack => run_quack(&cli.robot_socket),
        Namespace::Configure { file, list, json } => {
            let result = if list {
                configure::list(&file, json)
            } else {
                configure::run(&file, &cli.robot_socket)
            };
            result.map_err(|e| Failure::new(exit::FAILED, e))
        }
    }
}

fn compact(value: &impl serde::Serialize) -> String {
    serde_json::to_string(value).unwrap_or_default()
}
