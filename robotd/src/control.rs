//! Turning sensors and a command into joint targets — and scheduling the skills.
//!
//! Everything here is pure computation between [`duck_control::io::RobotIo::read`] and the
//! safety layer's `apply`. It holds no IO handle — by construction it cannot command a
//! motor, only propose targets.
//!
//! The tick, in order:
//!
//! ```text
//! skill windows ← advance / expire (roulade window, kick timer, ground-pick phase, sit↔stand rise)
//! command      ← the caller's smoothed command, re-encoded for the active skill
//! net          ← roulade > kick > ground pick > sit/rise > stand-by-magnitude > walk
//! action       ← ONNX
//! targets      ← home pose + action_scale × action
//! filters      ← optional first-order low-pass on head and legs
//! ```
//!
//! The priority chain and every numeric default come from `microduck_runtime`'s
//! `control_step`, which this replaces. Two of its subtleties are worth naming because they
//! are easy to "fix" by accident:
//!
//!  - **A kick window runs at standing tuning.** The kick's observation carries an all-zero
//!    command, and in the prototype the standing transition fires on exactly that — so a
//!    kick runs at `standing_action_scale` and the softened standing gain. Kept, because
//!    the kicks were tuned against it.
//!  - **The sitstand *rise* also runs at the standing gain** (its command is all-zero),
//!    while the *sit* does not (its posture flag makes the twist magnitude 1). Same
//!    mechanism, same reason.
//!
//! One deliberate divergence: the prototype tracks the standing action scale by
//! saving/restoring `action_scale` on transitions, which can leave a stale value behind
//! after a sit→stand cycle until the next walk. Here scale and gain are recomputed from
//! the active state every tick — same values on every path that matters, no leftovers.

use duck_control::fall::FallPredictor;
use duck_control::imu::ImuData;
use duck_control::model::NUM_JOINTS;
use duck_control::obs::{ACTION_LEN, OBS_LEN, Command, Observation};
use duck_control::policy::{Net, Policy, PolicyError, PrecisionPolicy};
use duck_ipc_proto::PrecisionAxis;
use std::time::{Duration, Instant};

use crate::precision_motion::PrecisionMotion;

/// Joint indices the head low-pass covers: neck_pitch, head_pitch, head_yaw, head_roll.
const HEAD_JOINTS: std::ops::Range<usize> = 5..9;
const SEATED_KNEE_FLEXION: f64 = 1.0;
const SEATED_LEG_SPEED: f64 = 0.35;
const SEATED_GYRO_SPEED: f64 = 0.3;
const SEATED_GRAVITY_Z: f64 = -0.85;
const SEATED_STABILITY: Duration = Duration::from_millis(300);

/// How recently a request must have arrived, at the end of a chaining skill's window, for
/// another to start. The prototype chains roulade on "X still held at the window boundary";
/// here the client holds the button by re-sending the request every tick, so "held" is "a
/// request landed within the last few ticks". 150 ms is seven ticks — generous against a
/// dropped packet, far too short to mistake a fresh press for a hold.
const CHAIN_WINDOW: f64 = 0.15;
const SKILL_COMPLETION_TIMEOUT: Duration = Duration::from_secs(5);

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Tuning {
    /// Scales raw policy output before it becomes a joint offset. The prototype's current
    /// alpha default.
    pub action_scale: f64,
    /// The standing policy is trained to be applied whole.
    pub standing_action_scale: f64,
    /// Standing runs softer, at this fraction of the running gain. `--standing-kp-ratio`.
    pub standing_gain_ratio: f64,
    pub gain: u16,
    /// First-order low-pass on the head joints. `None` is no filtering. The alpha policies
    /// are trained with 0.5 — it must match training or transfer degrades.
    pub head_lowpass: Option<f64>,
    /// Same, for the ten leg joints. Trained with 0.7.
    pub legs_lowpass: Option<f64>,
}

impl Default for Tuning {
    fn default() -> Self {
        Self {
            action_scale: 0.9,
            standing_action_scale: 1.0,
            standing_gain_ratio: 0.8,
            gain: 200,
            head_lowpass: Some(0.5),
            legs_lowpass: Some(0.7),
        }
    }
}

/// The scripted-skill numbers, resolved per mode by `params` — from the installed set's
/// manifest where it says, and from the prototype's literals where it does not.
#[derive(Debug, Clone, PartialEq)]
pub struct SkillTuning {
    /// One ground-pick cycle, seconds.
    pub ground_pick_period: f64,
    /// The ground pick hands back at this fraction of its cycle. The current pickup
    /// completes phase 1.0 so its return finishes before handing back.
    pub ground_pick_end_phase: f64,
    pub ground_pick_action_scale: f64,
    /// Gain multiplier while the pick runs.
    pub ground_pick_gain_ratio: f64,
    /// How long the sitstand network rises (posture flag 0) before the main policy takes over.
    /// 1 s is enough on the robot — velstand owns the tail of the rise fine.
    pub sitstand_rise_s: f64,
    /// How long the seat takes to settle after the posture flag flips: the ~2 s glide the
    /// network is trained on. The shutdown sit waits this plus a second before easing into the
    /// rest pose.
    pub sitstand_ramp_s: f64,
    /// The one-shot skills, in priority order — name, duration, whether holding chains, and
    /// what each changes about the robot while it runs. Config, resolved over the built-ins.
    pub skills: Vec<robotd_params::SkillDef>,
}

impl Default for SkillTuning {
    fn default() -> Self {
        Self {
            ground_pick_period: 4.0,
            ground_pick_end_phase: robotd_params::DEFAULT_GROUND_PICK_END_PHASE,
            ground_pick_action_scale: 1.0,
            ground_pick_gain_ratio: 1.0,
            sitstand_rise_s: robotd_params::DEFAULT_SITSTAND_RISE_S,
            sitstand_ramp_s: robotd_params::DEFAULT_SITSTAND_RAMP_S,
            skills: Vec::new(),
        }
    }
}

/// One tick's worth of decisions, for the caller to act on and report.
#[derive(Debug, Clone, PartialEq)]
pub struct Step {
    pub targets: [f64; NUM_JOINTS],
    /// Which network drove, as the wire label: `walk`, `stand`, `ground_pick`, `sit`, `rise`,
    /// or a configured skill's own name.
    ///
    /// Borrowed for the fixed set and owned for a skill, whose name comes from config rather
    /// than from this build — which is the whole point of a skill being config.
    pub label: std::borrow::Cow<'static, str>,
    /// What the gain should be for this tick.
    pub gain: u16,
    /// A scripted or precision move is mid-flight, regardless of the current twist.
    /// Unlike `Controller::busy()`, this includes precision motion.
    pub busy: bool,
}

/// The exact policy tensors assembled during one successful or attempted step.
///
/// This stays out of [`Step`] because motion control does not otherwise need to retain an
/// observation or raw action after deriving its joint targets. The optional caller-owned value
/// lets a recorder copy those tensors without making the normal 50 Hz path allocate.
#[derive(Debug, Clone, Copy)]
pub struct PolicyTrace {
    pub observation: [f32; OBS_LEN],
    pub observation_built: bool,
    /// `None` when inference failed after the observation was assembled.
    pub action: Option<[f32; ACTION_LEN]>,
}

impl Default for PolicyTrace {
    fn default() -> Self {
        Self {
            observation: [0.0; OBS_LEN],
            observation_built: false,
            action: None,
        }
    }
}

/// Where the robot is in the sit↔stand cycle.
#[derive(Debug, Clone, Copy, PartialEq)]
enum Sit {
    Up,
    /// The sit command is active and the measured seat has yet to settle.
    SittingDown { stable_for: Duration },
    /// The policy was disabled before the seated pose was confirmed.
    PausedDescent,
    /// The sitstand network holds the seat (posture flag 1).
    Sitting,
    /// Warm the sitstand network in the seat before an automatic rise.
    Settling { remaining: f64 },
    /// Rise automatically after the seat has settled.
    AutoRising { remaining: f64 },
    /// The sitstand network rises (posture flag 0) for the remaining seconds, then the
    /// main policy takes over.
    Rising {
        remaining: f64,
    },
}

/// A one-shot skill mid-flight.
#[derive(Debug, Clone, Copy)]
struct ActiveSkill {
    /// Index into the resolved skill list, which is also [`Net::Skill`]'s index.
    index: usize,
    /// Whether it is doing the thing or coming back from it.
    phase: SkillPhase,
    /// Seconds left in this phase.
    remaining: f64,
    /// Monotonic deadline for skills that report their own completion.
    completion_deadline: Option<Instant>,
    /// Seconds left during which another request still counts as the button being held.
    /// Roulade's chaining, generalised: counted down every tick, refreshed by each request
    /// that lands while the skill runs, and positive at the end of a window means start
    /// another.
    chain: f64,
}

impl ActiveSkill {
    /// The clock a `time_phase` clip reads, from how much of its window has been spent.
    ///
    /// `remaining` is counted down by the control period once per step, so this is control
    /// time: a loop that stalls resumes the clip where it was instead of skipping ahead. And it
    /// starts at `duration` on every activation and chained replay, so each run starts at
    /// phase 0 with no state of its own to reset.
    fn time_phase(self, duration: f64, period: f64) -> [f64; 3] {
        duck_control::roll_phase::time_phase_command(duration - self.remaining, period)
    }

    fn timed_out(self, now: Instant, completed: bool) -> bool {
        self.completion_deadline.is_some_and(|deadline| now >= deadline) && !completed
    }
}

/// Which half of a skill is running.
///
/// Most skills only ever have the first. The second exists for a policy that does not end
/// itself — one that holds until told otherwise — where handing straight back to walk would
/// give it a robot mid-pose.
#[derive(Debug, Clone, Copy, PartialEq)]
enum SkillPhase {
    /// Driving `command`, for `duration`.
    Holding,
    /// Driving `unwind`, for `unwind_s`, before handing back.
    Unwinding,
}

/// Which network drove the robot on the last step, as a policy change needs to know it.
///
/// [`Net`] with the skill index replaced by the skill's name, because an index is only meaningful
/// against one skill list and a change may be about to install another.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Driving {
    Walk,
    Velstand,
    Stand,
    /// The sitstand network, in motion: rising, or the tick the flag flipped.
    SitStand,
    /// The sitstand network holding the seat. Parked, not travelling — the one driving state a
    /// network can be swapped under without the robot noticing, which is why it is its own
    /// variant rather than a flag beside `SitStand`.
    Seated,
    GroundPick,
    /// A one-shot skill, by its config name.
    Skill(String),
}

impl Driving {
    pub fn is_walking(&self) -> bool {
        matches!(self, Self::Walk | Self::Velstand)
    }
}

impl std::fmt::Display for Driving {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Driving::Walk => f.write_str("walk"),
            Driving::Velstand => f.write_str("velstand"),
            Driving::Stand => f.write_str("stand"),
            Driving::SitStand => f.write_str("sitstand"),
            Driving::Seated => f.write_str("seated"),
            Driving::GroundPick => f.write_str("ground_pick"),
            Driving::Skill(name) => f.write_str(name),
        }
    }
}

pub struct Controller {
    policy: Policy,
    precision_policy: Option<PrecisionPolicy>,
    precision_motion: Option<PrecisionMotion>,
    /// Model reference used by observations and action decoding.
    home: [f64; NUM_JOINTS],
    /// Physical pose held when no loaded network owns the robot.
    home_target: [f64; NUM_JOINTS],
    /// Each network's own reference when the bundle mixes them (`[policy] per_policy_home`).
    /// Empty, the default, means every network uses `home`.
    net_homes: Vec<(Net, [f64; NUM_JOINTS])>,
    /// The reference `last_action` is expressed against. `None` while the history is a fresh
    /// zero, which belongs to whichever network runs next.
    action_home: Option<[f64; NUM_JOINTS]>,
    tuning: Tuning,
    skills: SkillTuning,
    /// Raw previous policy output, which the observation feeds back. Raw, not scaled: the
    /// policy was trained observing its own output, not the actuator command derived from
    /// it. Shared across every network, as the prototype shares it.
    last_action: [f32; ACTION_LEN],
    /// Previous filtered targets, kept only for the low-pass. `None` until the first tick,
    /// so the filter starts from reality rather than dragging up from zero.
    previous: Option<[f64; NUM_JOINTS]>,
    /// Ground-pick phase, 0..`skills.ground_pick_end_phase`. `None` when inactive.
    ground_pick: Option<f64>,
    /// **A running skill switches the fall reflex off**, because `busy()` is what gates the
    /// limp-fall predictor and any active skill makes it true. That was uncontroversial when
    /// every one-shot was under a second; a skill configured to hold for ten is a robot with no
    /// fall reflex for ten seconds, which wants deciding rather than inheriting.
    ///
    /// The one-shot skill driving right now: which one, and how long it has left.
    ///
    /// One field where there were three, because a kick and a roulade were the same thing
    /// with different numbers.
    active: Option<ActiveSkill>,
    skill_recovery: Option<FallPredictor>,
    roll_phase: Option<duck_control::roll_phase::RollPhase>,
    roll_heading: duck_control::roll_phase::RollHeadingReference,
    sit: Sit,
    /// The ordinary network on the last step; `None` before the first or during precision.
    last_net: Option<Net>,
    force_walk: bool,
}

impl Controller {
    pub fn managed_models(&self, cfg: &robotd_params::ResolvedPolicy) -> Vec<duck_ipc_proto::ManagedModel> {
        let mut models = Vec::new();
        let mut add = |id: &str, net: Net| {
            if let Some((path, digest)) = self.policy.network_identity(net) {
                let sha256 = digest.iter().map(|byte| format!("{byte:02x}")).collect();
                models.push(duck_ipc_proto::ManagedModel {
                    id: id.to_owned(), path: path.display().to_string(), sha256, active: false,
                });
            }
        };
        add("walk", Net::Walk);
        add("velstand", Net::Velstand);
        add("stand", Net::Stand);
        add("sitstand", Net::SitStand);
        add("ground_pick", Net::GroundPick);
        for (index, skill) in cfg.skills.iter().enumerate() {
            add(&skill.name, Net::Skill(index));
        }
        if cfg.velstand_available && !self.policy.has_velstand() {
            models.push(duck_ipc_proto::ManagedModel {
                id: "velstand".into(), path: String::new(), sha256: String::new(), active: false,
            });
        }
        models
    }

    pub fn new(
        policy: Policy,
        tuning: Tuning,
        skills: SkillTuning,
        home: [f64; NUM_JOINTS],
        home_target: [f64; NUM_JOINTS],
    ) -> Self {
        Self {
            policy,
            precision_policy: None,
            precision_motion: None,
            home,
            home_target,
            net_homes: Vec::new(),
            action_home: None,
            tuning,
            skills,
            last_action: [0.0; ACTION_LEN],
            previous: None,
            ground_pick: None,
            active: None,
            skill_recovery: None,
            roll_phase: None,
            roll_heading: Default::default(),
            sit: Sit::Up,
            last_net: None,
            force_walk: false,
        }
    }

    pub fn home(&self) -> [f64; NUM_JOINTS] {
        self.home
    }

    /// Let each network read and command the joints around its own declared reference.
    pub fn with_net_homes(mut self, homes: Vec<(Net, [f64; NUM_JOINTS])>) -> Self {
        self.net_homes = homes;
        self
    }

    /// The reference of the network that will actually run for `net`: its own when the bundle
    /// mixes references, following the same fallback to walking as `Policy::infer`.
    fn home_of(&self, net: Net) -> [f64; NUM_JOINTS] {
        let find = |wanted: Net| self.net_homes.iter().find(|(net, _)| *net == wanted).map(|(_, home)| *home);
        find(net).or_else(|| find(Net::Walk)).unwrap_or(self.home)
    }

    pub fn home_target(&self) -> [f64; NUM_JOINTS] {
        self.home_target
    }

    /// Temporarily select the walking network for tracking or a manual stop handoff.
    pub fn set_force_walk(&mut self, active: bool) {
        self.force_walk = active;
    }

    /// When automatic stand selection is enabled, settle after it actually takes over.
    /// Walk-only bundles must remain usable without automatic stand selection.
    pub fn target_correction_policy_ready(&self) -> bool {
        if self.policy.has_velstand() {
            self.last_net == Some(Net::Velstand)
        } else {
            !self.policy.will_stand(0.0) || self.last_net == Some(Net::Stand)
        }
    }

    /// Install the preloaded policy without loading files in the control loop. On failure
    /// the caller keeps ownership, so a rejected controller swap cannot discard the model.
    pub fn install_precision_policy(
        &mut self,
        policy: PrecisionPolicy,
    ) -> Result<(), (PrecisionPolicy, PolicyError)> {
        if self.precision_policy.is_some() {
            return Err((policy, PolicyError::Inference("precision policy already installed".into())));
        }
        if let Err(error) = check_precision_home(&self.home, &policy.home()) {
            return Err((policy, error));
        }
        self.precision_policy = Some(policy);
        Ok(())
    }

    /// Detach the policy for storage while no controller exists, ending any active motion.
    pub fn take_precision_policy(&mut self) -> Option<PrecisionPolicy> {
        self.cancel_precision();
        self.precision_policy.take()
    }

    /// Move the preloaded policy and any active motion to a replacement controller atomically.
    /// Call before `carry_over`; a failed HOME check leaves the source untouched.
    pub fn transfer_precision_from(&mut self, from: &mut Controller) -> Result<(), PolicyError> {
        self.check_precision_transfer_from(from)?;
        if from.precision_policy.is_none() {
            return Ok(());
        }
        self.precision_policy = from.precision_policy.take();
        self.precision_motion = from.precision_motion.take();
        if self.precision_motion.is_some() {
            self.policy.reset();
            self.last_action = from.last_action;
            self.action_home = from.action_home;
            self.previous = from.previous;
            self.last_net = None;
        }
        Ok(())
    }

    pub fn check_precision_transfer_from(&self, from: &Controller) -> Result<(), PolicyError> {
        let Some(policy) = from.precision_policy.as_ref() else { return Ok(()); };
        if self.precision_policy.is_some() {
            return Err(PolicyError::Inference("precision policy already installed".into()));
        }
        check_precision_home(&self.home, &policy.home())
    }

    /// Begin a displacement using the loaded policy and the caller's monotonic clock.
    pub fn start_precision(
        &mut self,
        axis: PrecisionAxis,
        value: f64,
        now: Instant,
    ) -> Result<(), &'static str> {
        if self.precision_motion.is_some() {
            return Err("precision motion already running");
        }
        if self.busy() || self.active.is_some() || self.sit != Sit::Up {
            return Err("another scripted motion or seat posture is active");
        }
        let motion = PrecisionMotion::new(now, axis, value)?;
        let policy = self.precision_policy.as_mut().ok_or("no precision policy loaded")?;
        policy.reset();
        // The regular network has stopped driving. Its recurrent state must not survive
        // the excursion, but the physical last action and filter anchor must survive.
        self.policy.reset();
        self.precision_motion = Some(motion);
        Ok(())
    }

    /// Stop the sequence without changing the last action supplied to the next policy.
    pub fn cancel_precision(&mut self) {
        self.precision_motion = None;
    }

    /// Separate from `busy()`, which the main loop uses to cancel gamepad velocity.
    pub fn precision_active(&self) -> bool {
        self.precision_motion.is_some()
    }

    /// The ordinary network that drove on the last step, or `None` during precision.
    pub fn driving(&self) -> Option<Driving> {
        Some(match self.last_net? {
            Net::Walk => Driving::Walk,
            Net::Velstand => Driving::Velstand,
            Net::Stand => Driving::Stand,
            Net::SitStand if self.is_seated() => Driving::Seated,
            Net::SitStand => Driving::SitStand,
            Net::GroundPick => Driving::GroundPick,
            Net::Skill(index) => Driving::Skill(
                self.skills
                    .skills
                    .get(index)
                    .map_or_else(|| index.to_string(), |d| d.name.clone()),
            ),
        })
    }

    /// Pick up where `from` left off.
    ///
    /// For a controller built to replace one whose driving network it has *not* changed — a new
    /// `walk` under a robot that is sitting, a new `stand` under one that is walking. The seat,
    /// the skill mid-flight, the ground-pick phase, the last action the observation feeds back
    /// and the low-pass anchor all carry across, so the swap is invisible: the next tick runs the
    /// same network from the same state, and the replaced one is simply there when it is next
    /// selected. A fresh controller in its place would start `Sit::Up`, which under a seated
    /// robot is a stand-up nobody asked for.
    ///
    /// The caller has checked that the network driving is unchanged, and that the skill list is
    /// unchanged if a skill is what is driving — `active` addresses that list by index. The one
    /// exception is a seated robot, which carries across whatever changed: the seat is a static
    /// pose on a constant flag, and any sitstand network asked to hold it holds it.
    pub fn carry_over(&mut self, from: &Controller) {
        self.policy.carry_over(&from.policy);
        self.last_action = from.last_action;
        self.action_home = from.action_home;
        self.previous = from.previous;
        self.ground_pick = from.ground_pick;
        self.active = from.active;
        self.skill_recovery = from.skill_recovery.clone();
        self.roll_phase = from.roll_phase;
        self.roll_heading = from.roll_heading;
        self.sit = from.sit;
        self.last_net = from.last_net;
    }

    /// Keep the policy's existing head filter anchored to externally driven joints.
    pub fn anchor_head_targets(&mut self, targets: [f64; 2]) {
        if let Some(previous) = self.previous.as_mut() {
            previous[6] = targets[0];
            previous[7] = targets[1];
        }
    }

    /// Reset the feedback state.
    ///
    /// Called when the policy is re-enabled, so a robot that sat disabled for a minute does
    /// not resume with a stale action in its observation and a filter anchored to wherever
    /// it was before. Recurrent networks also discard their episode memory. Cancel the
    /// one-shot selection with that memory, or Start replays an interrupted skill from
    /// its initial state without a new request. The latched seat posture stays unchanged.
    pub fn reset(&mut self) {
        self.policy.reset();
        self.roll_heading.clear();
        self.cancel_scripted_actions();
        self.last_action = [0.0; ACTION_LEN];
        self.action_home = None;
        self.previous = None;
    }

    /// A rest ended limp; discard the seat and scripted move before the next initialization.
    pub fn forget(&mut self) {
        self.reset();
        self.ground_pick = None;
        self.active = None;
        self.skill_recovery = None;
        self.sit = Sit::Up;
    }

    /// An explicit stop ends a rise and cancels automatic settling while retaining a seat.
    pub fn stop_moves(&mut self) {
        self.reset();
        self.sit = match self.sit {
            Sit::SittingDown { .. } => Sit::PausedDescent,
            Sit::Settling { .. } => Sit::Sitting,
            Sit::Rising { .. } | Sit::AutoRising { .. } => Sit::Up,
            other => other,
        };
    }

    /// Restart a known seated policy from measured joints, settle, then rise.
    pub fn settle_then_rise(&mut self, pose: &[f64; NUM_JOINTS]) {
        let offsets = std::array::from_fn(|joint| pose[joint] - self.home[joint]);
        self.last_action = Observation::gather_action(&offsets);
        self.action_home = Some(self.home);
        self.previous = Some(*pose);
        self.sit = Sit::Settling { remaining: self.skills.sitstand_ramp_s };
    }

    /// Cancel transient skills while preserving the currently latched seat posture.
    pub fn cancel_scripted_actions(&mut self) {
        self.cancel_precision();
        self.ground_pick = None;
        self.active = None;
        self.roll_phase = None;
    }

    pub fn cancel_unwritten_sit(&mut self) {
        if matches!(self.sit, Sit::SittingDown { .. }) {
            self.sit = Sit::Up;
        }
    }

    pub fn has_sitstand(&self) -> bool {
        self.policy.has_sitstand()
    }

    /// Duration of the configured sit transition.
    pub fn sit_ramp_secs(&self) -> f64 {
        self.skills.sitstand_ramp_s
    }

    /// The sit transition followed by a second of holding the seat.
    pub fn shutdown_sit_secs(&self) -> f64 {
        self.sit_ramp_secs() + 1.0
    }

    pub fn is_sitting(&self) -> bool {
        matches!(self.sit, Sit::SittingDown { .. } | Sit::PausedDescent | Sit::Sitting | Sit::Settling { .. })
    }

    pub fn is_seated(&self) -> bool {
        self.sit == Sit::Sitting
    }

    pub fn seat_transition_active(&self) -> bool {
        matches!(self.sit, Sit::SittingDown { .. } | Sit::Settling { .. } | Sit::Rising { .. } | Sit::AutoRising { .. })
    }

    pub fn observe_seat(&mut self, sensors: Option<&duck_control::Sensors>, period: Duration) {
        let Sit::SittingDown { stable_for } = &mut self.sit else { return; };
        // Both knees must reach the seated range. A still upright or toppled robot
        // can have the same low joint speeds as a robot holding its seat.
        let stable = sensors.is_some_and(|sample| {
            let [left_knee, right_knee] = [sample.positions[3], sample.positions[13]];
            left_knee.is_finite() && left_knee >= SEATED_KNEE_FLEXION
                && right_knee.is_finite() && right_knee <= -SEATED_KNEE_FLEXION
                && sample.imu.gravity[2].is_finite() && sample.imu.gravity[2] <= SEATED_GRAVITY_Z
                && sample.imu.gyro.iter().all(|speed| speed.abs() < SEATED_GYRO_SPEED)
                && sample.velocities[..5].iter().chain(&sample.velocities[10..])
                    .all(|speed| speed.abs() < SEATED_LEG_SPEED)
        });
        if !stable {
            *stable_for = Duration::ZERO;
            return;
        }
        *stable_for += period;
        if *stable_for >= SEATED_STABILITY {
            self.sit = Sit::Sitting;
        }
    }

    /// Whether the unmodified command would select the walking network.
    pub fn walks_for(&self, command: &Command) -> bool {
        self.policy.has_walking()
            && !self.precision_active()
            && self.sit == Sit::Up
            && self.ground_pick.is_none()
            && self.active.is_none()
            && (self.policy.has_velstand() || self.force_walk
                || !self.policy.will_stand(command.twist_magnitude()))
    }

    /// A scripted move is mid-flight. Sitting itself is not busy — a seated robot is
    /// parked, not travelling.
    pub fn busy(&self) -> bool {
        self.skill_recovering()
            || self.ground_pick.is_some()
            || (self.active.is_some()
                && !self.roll_phase.is_some_and(|phase| phase.completed && !phase.holds_inverted()))
            || self.seat_transition_active()
    }

    /// A scripted policy may continue holding its final phase after `busy()` clears.
    pub fn scripted_active(&self) -> bool {
        self.ground_pick.is_some() || self.active.is_some()
            || self.seat_transition_active()
    }

    pub fn active_skill_name(&self) -> Option<&str> {
        if let Some(skill) = self.active
            && !self.roll_phase.is_some_and(|phase| phase.completed && !phase.holds_inverted())
        {
            return self.skills.skills.get(skill.index).map(|definition| definition.name.as_str());
        }
        if self.ground_pick.is_some() {
            Some("ground_pick")
        } else {
            self.seat_transition_active().then_some("sit_toggle")
        }
    }

    pub fn skill_timed_out(&self, now: Instant) -> bool {
        self.active.is_some_and(|active| active.timed_out(now, self.policy.skill_completed(active.index)))
    }

    pub fn expire_skill(&mut self, now: Instant, pose: [f64; NUM_JOINTS]) -> Option<String> {
        if !self.skill_timed_out(now) {
            return None;
        }
        let name = self.active_skill_name()?.to_owned();
        self.stop_moves();
        self.previous = Some(pose);
        self.skill_recovery = Some(FallPredictor::new(Default::default()));
        Some(name)
    }

    /// A clock-driven clip is running. It keeps the robot on its feet by design, unlike a
    /// roulade, a ground pick or a sit, so the fall reflex stays on under it.
    pub fn clip_active(&self) -> bool {
        self.active.is_some_and(|active| self.policy.skill_time_phase(active.index).is_some())
    }

    pub fn skill_recovering(&self) -> bool {
        self.skill_recovery.is_some()
    }

    pub fn observe_skill_recovery(&mut self, imu: Option<&ImuData>, period: Duration) {
        let Some(recovery) = self.skill_recovery.as_mut() else { return; };
        if let Some(imu) = imu {
            recovery.observe(imu, period);
            if recovery.standing_confirmed() {
                self.skill_recovery = None;
            }
        } else {
            recovery.reset();
        }
    }

    pub fn release_completed_roll(&mut self) {
        if self.roll_phase.is_some_and(|phase| phase.completed && !phase.holds_inverted()) {
            self.release_roll_hold();
        }
    }

    /// Start a one-shot ground pick from the standing posture.
    pub fn start_ground_pick(&mut self) -> Result<(), &'static str> {
        if self.skill_recovering() {
            return Err("recovering after a skill timed out");
        }
        if self.active.is_some_and(|active| active.completion_deadline.is_some()) {
            return Err("a scripted move is already running");
        }
        if self.seat_transition_active() {
            return Err("a sit or stand transition is running");
        }
        if self.sit != Sit::Up {
            return Err("stand up before starting this skill");
        }
        if !self.policy.has_ground_pick() {
            return Err("no ground-pick policy loaded");
        }
        if self.ground_pick.is_some() {
            return Err("ground pick already running");
        }
        if self.roll_phase.is_some_and(|phase| !phase.completed) {
            return Err("a roll is in progress");
        }
        self.cancel_precision();
        self.release_roll_hold();
        self.ground_pick = Some(0.0);
        Ok(())
    }

    /// Every one-shot skill this robot has, in priority order — what a client may ask for.
    /// The bank tag a skill plays when it starts, if its definition names one.
    pub fn skill_sound(&self, index: usize) -> Option<&str> {
        self.skills.skills.get(index)?.sound.as_deref()
    }

    pub fn skill_names(&self) -> Vec<String> {
        self.skills
            .skills
            .iter()
            .take(self.policy.skill_count())
            .map(|skill| skill.name.clone())
            .collect()
    }

    /// Start a one-shot skill, or — for a chaining one already running — keep the chain alive.
    ///
    /// `Ok(true)` started it; `Ok(false)` refreshed a running one, and the caller should stay
    /// quiet about that, because a held button lands here fifty times a second.
    ///
    /// The gating is the prototype's, generalised. A scripted move blocks another, except that
    /// a chaining skill may preempt one that is not chaining — which is how the X press could
    /// always roll out of a kick's tail or out of the seat. A ground pick blocks everything, as
    /// it always has.
    pub fn start_skill(&mut self, index: usize) -> Result<bool, &'static str> {
        if self.skill_recovering() {
            return Err("recovering after a skill timed out");
        }
        if self.seat_transition_active() {
            return Err("a sit or stand transition is running");
        }
        let Some(def) = self.skills.skills.get(index) else {
            return Err("no such skill on this robot");
        };
        let (duration, chains) = (def.duration, def.chain);
        let completion_controlled = self.policy.skill_completion_controlled(index);
        if (completion_controlled || duck_ipc_proto::is_custom_model_id(&def.name)) && self.sit != Sit::Up {
            return Err("stand up before starting this skill");
        }
        let roll_phase = self.policy.skill_phase(index);
        if def.name == "headstand" && !roll_phase.is_some_and(|phase| phase.holds_inverted()) {
            return Err("headstand requires a headstand_phase policy");
        }
        if roll_phase.is_some_and(|phase| phase.holds_inverted()) && self.sit != Sit::Up {
            return Err("stand up before starting a headstand");
        }

        if let Some(active) = self.active.as_mut()
            && let Some(phase) = self.roll_phase
        {
            if active.index == index && (!phase.completed || active.chain > 0.0) {
                active.chain = CHAIN_WINDOW;
                return Ok(false);
            }
            if !phase.completed {
                return Err("a roll is in progress");
            }
        }
        self.release_roll_hold();

        if let Some(active) = &mut self.active {
            if active.index == index && chains {
                active.chain = CHAIN_WINDOW;
                return Ok(false);
            }
            if active.completion_deadline.is_some() {
                return Err("a scripted move is already running");
            }
            if !chains {
                return Err("a scripted move is already running");
            }
        }
        if self.ground_pick.is_some() {
            return Err("a ground pick is running");
        }
        self.cancel_precision();
        self.active = Some(ActiveSkill {
            index,
            phase: SkillPhase::Holding,
            remaining: duration,
            completion_deadline: completion_controlled.then(|| Instant::now() + SKILL_COMPLETION_TIMEOUT),
            chain: if roll_phase.is_some() { CHAIN_WINDOW } else { 0.0 },
        });
        self.roll_phase = roll_phase;
        self.roll_heading.clear();
        if roll_phase.is_some() || completion_controlled {
            self.policy.reset();
            if roll_phase.is_some_and(|phase| !phase.holds_inverted()) {
                self.last_action.fill(0.0);
                self.action_home = None;
            }
        }
        if roll_phase.is_some_and(|phase| phase.holds_inverted()) {
            // Same settled-pose action history as the Python headstand trigger.
            let settled = [
                -0.019880, -0.084759, -0.389621, -0.041503, 0.356091,
                0.285178, 0.428532, -0.008422, 0.001141,
                0.031818, 0.087306, 0.393430, 0.010875, -0.382988,
            ];
            for (index, target) in settled.into_iter().enumerate() {
                let joint = if index < duck_control::model::MOUTH_INDEX {
                    index
                } else {
                    index + 1
                };
                self.last_action[index] = (target - self.home[joint]) as f32;
            }
            self.action_home = Some(self.home);
        }
        Ok(true)
    }

    /// Sit if standing, stand if sitting. Refused mid-rise, as the prototype refuses it
    /// while a stand transition is in flight.
    pub fn sit_toggle(&mut self) -> Result<&'static str, &'static str> {
        if self.skill_recovering() {
            return Err("recovering after a skill timed out");
        }
        if self.active.is_some_and(|active| active.completion_deadline.is_some()) {
            return Err("a scripted move is already running");
        }
        if self.roll_phase.is_some_and(|phase| !phase.completed) {
            return Err("a roll is in progress");
        }
        self.release_roll_hold();
        match self.sit {
            Sit::Up => {
                if !self.policy.has_sitstand() {
                    return Err("no sitstand policy loaded");
                }
                self.cancel_precision();
                self.sit = Sit::SittingDown { stable_for: Duration::ZERO };
                Ok("sit")
            }
            Sit::Sitting => {
                self.cancel_precision();
                self.sit = Sit::Rising {
                    remaining: self.skills.sitstand_rise_s,
                };
                Ok("stand")
            }
            Sit::SittingDown { .. } | Sit::PausedDescent => Err("the robot is still sitting down"),
            Sit::Settling { .. } => Err("still settling in the seat"),
            Sit::Rising { .. } | Sit::AutoRising { .. } => Err("already standing up"),
        }
    }

    /// Engage the sit for the shutdown sequence. The caller owns the timing (sit for a few
    /// seconds, then cut torque and power off); this just puts the sitstand network in
    /// charge with the posture flag at 1.
    pub fn begin_shutdown_sit(&mut self) {
        self.skill_recovery = None;
        self.cancel_scripted_actions();
        self.sit = Sit::Sitting;
    }

    /// One tick, optionally preserving the exact ONNX input and output.
    ///
    /// `body_active` says a client is holding the body-pose mode: the twist is zeroed and
    /// the standing network drives (by magnitude where it is selectable, forced where it is
    /// reserved), exactly as the prototype's B-button mode behaves. `scale_mult` multiplies
    /// the action scale — voltage adaptation, 1.0 when off.
    pub fn step_with_trace(
        &mut self,
        sensors: &duck_control::Sensors,
        command: &Command,
        body_active: bool,
        dt: f64,
        scale_mult: f64,
        trace: Option<&mut PolicyTrace>,
    ) -> Result<Step, PolicyError> {
        self.step_with_observation_gravity(sensors, command, body_active, dt, scale_mult, None, trace)
    }

    /// Override only observation gravity, preserving orientation used by skill phases.
    #[allow(clippy::too_many_arguments)]
    pub fn step_with_observation_gravity(
        &mut self,
        sensors: &duck_control::Sensors,
        command: &Command,
        body_active: bool,
        dt: f64,
        scale_mult: f64,
        observation_gravity: Option<[f64; 3]>,
        trace: Option<&mut PolicyTrace>,
    ) -> Result<Step, PolicyError> {
        self.step_with_selection(
            sensors, command, command.twist, body_active, dt, scale_mult, observation_gravity, trace,
        )
    }

    /// Select the base network using the operator's command before auxiliary yaw is added.
    #[allow(clippy::too_many_arguments)]
    pub fn step_with_selection(
        &mut self,
        sensors: &duck_control::Sensors,
        command: &Command,
        selection_twist: [f64; 3],
        body_active: bool,
        dt: f64,
        scale_mult: f64,
        observation_gravity: Option<[f64; 3]>,
        trace: Option<&mut PolicyTrace>,
    ) -> Result<Step, PolicyError> {
        self.step_with_selection_at(
            sensors, command, selection_twist, body_active, dt, scale_mult,
            observation_gravity, trace, Instant::now(),
        )
    }

    #[allow(clippy::too_many_arguments)]
    fn step_with_selection_at(
        &mut self,
        sensors: &duck_control::Sensors,
        command: &Command,
        selection_twist: [f64; 3],
        body_active: bool,
        dt: f64,
        scale_mult: f64,
        observation_gravity: Option<[f64; 3]>,
        mut trace: Option<&mut PolicyTrace>,
        now: Instant,
    ) -> Result<Step, PolicyError> {
        if self.sit == Sit::PausedDescent {
            self.sit = Sit::SittingDown { stable_for: Duration::ZERO };
        }
        let neutral = Command::default();
        let (command, selection_twist, body_active) = if self.skill_recovering() {
            (&neutral, [0.0; 3], false)
        } else {
            (command, selection_twist, body_active)
        };
        if let Some(motion) = self.precision_motion {
            if let Some(frame) = motion.frame(now) {
                return self.step_precision(sensors, frame, observation_gravity, trace);
            }
            self.cancel_precision();
        }
        if body_active || command.twist_magnitude() > 0.0 {
            self.release_roll_hold();
        }
        if let Some(active) = self.active
            && self.policy.skill_completion_controlled(active.index)
            && self.policy.skill_completed(active.index)
        {
            self.active = None;
        }
        // Expire windows first, so a tick after the deadline runs the next thing rather
        // than one more frame of a finished move — the prototype checks its timers at the
        // same point relative to inference.
        // The end of a window is a fork, as the prototype forks a roll: the button still held
        // — a request landed within the chain window — restarts it, and released hands back.
        // Only a chaining skill can take the first branch, so a kick still ends when it ends.
        if self.roll_phase.is_none()
            && let Some(active) = self.active
            && active.remaining <= 0.0
            && !self.policy.skill_completion_controlled(active.index)
        {
            let def = self.skills.skills.get(active.index);
            self.active = match active.phase {
                // A skill that does not end itself comes back first, so walk never inherits a
                // robot mid-pose. `unwind_s` of zero — the common case — skips straight past.
                SkillPhase::Holding if def.is_some_and(|d| d.unwind_s > 0.0) => Some(ActiveSkill {
                    phase: SkillPhase::Unwinding,
                    remaining: def.map_or(0.0, |d| d.unwind_s),
                    ..active
                }),
                // The end of a window is a fork, as the prototype forks a roll: the button still
                // held — a request landed within the chain window — restarts it, and released
                // hands back. Only a chaining skill can take that branch, so a kick still ends
                // when it ends, and a skill that unwound is finished either way.
                SkillPhase::Holding | SkillPhase::Unwinding => {
                    let chains = active.phase == SkillPhase::Holding
                        && def.is_some_and(|d| d.chain)
                        && active.chain > 0.0;
                    if chains {
                        // A chained replay is a new episode even though Net is unchanged.
                        self.policy.reset();
                    }
                    chains.then(|| ActiveSkill {
                        phase: SkillPhase::Holding,
                        remaining: def.map_or(0.0, |d| d.duration),
                        chain: 0.0,
                        ..active
                    })
                }
            };
        }
        if let Sit::Rising { remaining } | Sit::AutoRising { remaining } = self.sit
            && remaining <= 0.0
        {
            self.sit = Sit::Up;
        }
        if let Sit::Settling { remaining } = self.sit
            && remaining <= 0.0
        {
            self.sit = Sit::AutoRising { remaining: self.skills.sitstand_rise_s };
        }

        // Re-encode the command for the active skill and pick the network. The priority chain
        // is the prototype's, with its three one-shots now one entry: skill > ground pick >
        // sit/rise > stand-by-magnitude > walk, and the skills themselves ordered by config.
        let (net, effective, label) = if let Some(active) = self.active {
            // Head and body are zeroed whatever the phase — every one-shot published so far
            // declares them unused, and a policy trained with `zero_command_padding` expects
            // exactly that. Only the twist differs, and for most skills it is zero too, which is
            // what made the kick and roulade arms the same arm.
            let def = self.skills.skills.get(active.index);
            let twist = if self.policy.skill_zero_command(active.index) {
                [0.0; 3]
            } else if let Some(phase) = self.roll_phase.as_mut() {
                phase.update(sensors.imu.gravity, sensors.imu.quat)
                    .map_err(|error| PolicyError::Inference(error.into()))?
            } else if let (Some(period), Some(definition), SkillPhase::Holding) =
                (self.policy.skill_time_phase(active.index), def, active.phase)
            {
                active.time_phase(definition.duration, period)
            } else {
                def.map_or([0.0; 3], |definition| match active.phase {
                    SkillPhase::Holding => definition.command,
                    SkillPhase::Unwinding => definition.unwind,
                })
            };
            let label = def.map_or(std::borrow::Cow::Borrowed("skill"), |d| {
                std::borrow::Cow::Owned(match active.phase {
                    SkillPhase::Holding => d.name.clone(),
                    SkillPhase::Unwinding => format!("{}:unwind", d.name),
                })
            });
            let c = Command {
                twist,
                ..Command::default()
            };
            (Net::Skill(active.index), c, label)
        } else if let Some(phase) = self.ground_pick {
            // The twist slots carry the phase encoding; head and body are zero-padded,
            // mirroring the training env's `zero_command_padding`.
            let angle = std::f64::consts::TAU * phase;
            let c = Command {
                twist: [angle.cos(), angle.sin(), 0.0],
                ..Command::default()
            };
            (Net::GroundPick, c, "ground_pick".into())
        } else {
            // A posture-only bundle has no walking network. Ignore velocity, head and body
            // intents in that mode so a connected gamepad can select only standing or sit/rise.
            let mut c = if self.policy.has_walking() {
                *command
            } else {
                Command::default()
            };
            match self.sit {
                // The posture flag rides the twist vx slot: 1 = sit, 0 = stand. Head and
                // body slots stay live — the prototype keeps them in the buffer too.
                Sit::SittingDown { .. } | Sit::PausedDescent | Sit::Sitting | Sit::Settling { .. } => {
                    c.twist = [1.0, 0.0, 0.0];
                    (Net::SitStand, c, "sit".into())
                }
                Sit::Rising { .. } | Sit::AutoRising { .. } => {
                    c.twist = [0.0; 3];
                    (Net::SitStand, c, "rise".into())
                }
                Sit::Up => {
                    if body_active {
                        c.twist = [0.0; 3];
                    }
                    let selection = Command {
                        twist: if body_active { [0.0; 3] } else { selection_twist },
                        ..Command::default()
                    };
                    let standing = self.skill_recovering()
                        || (self.policy.will_stand(selection.twist_magnitude()) && !self.force_walk)
                        || (body_active && self.policy.has_standing());
                    let Some(net) = idle_net(
                        self.policy.has_velstand(),
                        self.policy.has_walking(),
                        self.policy.has_standing(),
                        self.policy.has_sitstand(),
                        standing,
                    ) else {
                        // Nothing loaded can hold an upright robot — a scripted move on its
                        // own (roulade, a kick) is a legitimate set, and the honest answer
                        // between moves is the home pose, held here rather than asked of a
                        // network that is not there.
                        self.previous = Some(self.home_target);
                        return Ok(Step {
                            targets: self.home_target,
                            gain: self.tuning.gain,
                            label: "held".into(),
                            busy: false,
                        });
                    };
                    let label = match net {
                        Net::Walk => "walk",
                        Net::Velstand => "velstand",
                        Net::Stand | Net::SitStand => "stand",
                        _ => unreachable!("idle policy selection only returns a base network"),
                    };
                    (net, c, label.into())
                }
            }
        };

        self.last_net = Some(net);

        // A network reads joint angles, its own previous output and its targets around its own
        // reference. When the history was written against another one, shift it so the targets
        // it stands for do not move.
        let home = self.home_of(net);
        if let Some(from) = self.action_home.filter(|from| *from != home) {
            rebase_action(&mut self.last_action, &from, &home);
        }
        self.action_home = Some(home);

        let mut observation_imu = sensors.imu;
        if let Some(gravity) = observation_gravity { observation_imu.gravity = gravity; }
        let mut observation = Observation::build(
            &observation_imu,
            &sensors.positions,
            &sensors.velocities,
            &home,
            &self.last_action,
            &effective,
        );
        if let Net::Skill(index) = net
            && self.policy.skill_relative_heading(index)
        {
            let heading = self.roll_heading.update(sensors.imu.quat)
                .map_err(|error| PolicyError::Inference(error.into()))?;
            observation.set_roll_heading(heading)
                .map_err(|error| PolicyError::Inference(error.into()))?;
        }

        if let Some(trace) = trace.as_deref_mut() {
            trace.observation.copy_from_slice(observation.as_slice());
            trace.observation_built = true;
            trace.action = None;
        }

        let action = self.policy.infer(&observation, net)?;
        if let Net::Skill(index) = net
            && self.policy.skill_completion_controlled(index)
            && self.policy.skill_completed(index)
        {
            // Completion belongs to this feedback sample. Reselect before publishing the
            // Kick action, changing history/filter anchors, or advancing any window: the
            // replacement policy alone owns this tick and advances its clocks once.
            self.active = None;
            return self.step_with_selection_at(
                sensors,
                command,
                selection_twist,
                body_active,
                dt,
                scale_mult,
                observation_gravity,
                trace,
                now,
            );
        }
        if let Some(trace) = trace.as_deref_mut() {
            trace.action = Some(action);
        }
        self.last_action = action;

        // Scale and gain follow the active state, recomputed every tick. "Standing tuning"
        // applies whenever the *effective* command is inside the standing threshold and the
        // standing network exists — which is how a kick window and the sitstand rise end up
        // at standing gain in the prototype, so they do here too.
        let standing_tuned = matches!(net, Net::Stand)
            || (matches!(net, Net::Skill(_) | Net::SitStand)
                && self.policy.will_stand(if self.roll_phase.is_some() { 0.0 } else { effective.twist_magnitude() }));
        let (scale, gain) = match net {
            // A skill's own overrides, falling back to the gait's — which is how a kick keeps
            // running at the standing tuning it was tuned against while a roulade can ask for
            // something else.
            Net::Skill(index) => {
                let overrides = self.skills.skills.get(index).map(|d| &d.params);
                let scale = overrides
                    .and_then(|o| o.action_scale)
                    .unwrap_or(if standing_tuned {
                        self.tuning.standing_action_scale
                    } else {
                        self.tuning.action_scale
                    });
                let ratio = overrides.and_then(|o| o.gain_ratio).unwrap_or({
                    if standing_tuned {
                        self.tuning.standing_gain_ratio
                    } else {
                        1.0
                    }
                });
                (scale, (self.tuning.gain as f64 * ratio).round() as u16)
            }
            Net::GroundPick => (
                self.skills.ground_pick_action_scale,
                (self.tuning.gain as f64 * self.skills.ground_pick_gain_ratio).round() as u16,
            ),
            Net::SitStand => (
                // The prototype's `start_sit_toggle` pins the scale at 1.0 for the whole
                // sit/rise cycle.
                1.0,
                if standing_tuned {
                    (self.tuning.gain as f64 * self.tuning.standing_gain_ratio).round() as u16
                } else {
                    self.tuning.gain
                },
            ),
            _ if standing_tuned => (
                self.tuning.standing_action_scale,
                (self.tuning.gain as f64 * self.tuning.standing_gain_ratio).round() as u16,
            ),
            _ => (self.tuning.action_scale, self.tuning.gain),
        };
        let scale = scale * scale_mult;

        let offsets = Observation::scatter_action(&action);
        let mut targets = [0.0; NUM_JOINTS];
        for joint in 0..NUM_JOINTS {
            targets[joint] = home[joint] + scale * offsets[joint];
        }

        if self.roll_phase.is_none()
            && let Some(previous) = self.previous
        {
            if let Some(alpha) = self.tuning.head_lowpass {
                for joint in HEAD_JOINTS {
                    targets[joint] = alpha * targets[joint] + (1.0 - alpha) * previous[joint];
                }
            }
            if let Some(alpha) = self.tuning.legs_lowpass {
                for (joint, target) in targets.iter_mut().enumerate() {
                    if HEAD_JOINTS.contains(&joint) || joint == duck_control::model::MOUTH_INDEX {
                        continue;
                    }
                    *target = alpha * *target + (1.0 - alpha) * previous[joint];
                }
            }
        }
        self.previous = Some(targets);

        // Advance the windows, after the tick that used them — the prototype advances its
        // phase after the motor write.
        if let Some(phase) = self.ground_pick.as_mut() {
            *phase += dt / self.skills.ground_pick_period;
            if *phase >= self.skills.ground_pick_end_phase {
                self.ground_pick = None;
            }
        }
        if let Some(active) = self.active.as_mut() {
            if self.roll_phase.is_none() {
                active.remaining -= dt;
            }
            active.chain = (active.chain - dt).max(0.0);
        }
        if let Sit::Settling { remaining } | Sit::Rising { remaining } | Sit::AutoRising { remaining } = &mut self.sit {
            *remaining -= dt;
        }

        Ok(Step {
            targets,
            label,
            gain,
            busy: self.busy(),
        })
    }

    fn release_roll_hold(&mut self) {
        if self.roll_phase.is_some_and(|phase| phase.completed) {
            self.active = None;
            self.roll_phase = None;
            self.roll_heading.clear();
        }
    }

    fn step_precision(
        &mut self,
        sensors: &duck_control::Sensors,
        frame: crate::precision_motion::Frame,
        observation_gravity: Option<[f64; 3]>,
        trace: Option<&mut PolicyTrace>,
    ) -> Result<Step, PolicyError> {
        let mut imu = sensors.imu;
        if let Some(gravity) = observation_gravity {
            imu.gravity = gravity;
        }
        let command = Command { twist: frame.command, ..Command::default() };
        let observation = Observation::build(
            &imu, &sensors.positions, &sensors.velocities, &self.home, &self.last_action, &command,
        );
        let mut trace = trace;
        if let Some(trace) = trace.as_deref_mut() {
            trace.observation.copy_from_slice(observation.as_slice());
            trace.observation_built = true;
            trace.action = None;
        }
        let policy = self.precision_policy.as_mut().ok_or_else(|| {
            PolicyError::Inference("active precision motion has no loaded policy".into())
        })?;
        let action = policy.infer(&observation)?;
        if let Some(trace) = trace {
            trace.action = Some(action);
        }
        self.last_action = action;
        self.action_home = Some(self.home);
        self.last_net = None;
        let offsets = Observation::scatter_action(&action);
        let targets = std::array::from_fn(|joint| self.home[joint] + offsets[joint]);
        self.previous = Some(targets);
        Ok(Step { targets, label: "precision_student".into(), gain: self.tuning.gain, busy: true })
    }
}

/// Match the controller HOME to the displacement policy at the same precision used
/// by ordinary policy bundles.
/// Re-express a raw action history against another joint reference: the joint offsets it
/// stands for, measured from `from`, become the same absolute angles measured from `to`.
fn rebase_action(action: &mut [f32; ACTION_LEN], from: &[f64; NUM_JOINTS], to: &[f64; NUM_JOINTS]) {
    let shift: [f64; NUM_JOINTS] = std::array::from_fn(|joint| from[joint] - to[joint]);
    for (value, shift) in action.iter_mut().zip(Observation::gather_action(&shift)) {
        *value += shift;
    }
}

fn check_precision_home(
    home: &[f64; NUM_JOINTS],
    precision_home: &[f64; NUM_JOINTS],
) -> Result<(), PolicyError> {
    for joint in 0..NUM_JOINTS {
        if joint == duck_control::model::MOUTH_INDEX {
            continue;
        }
        if !home[joint].is_finite()
            || !precision_home[joint].is_finite()
            || (home[joint] - precision_home[joint]).abs() > 1e-6
        {
            return Err(PolicyError::JointContract(format!(
                "precision HOME mismatch for {}: controller {}, precision {}",
                duck_control::model::JOINT_NAMES[joint], home[joint], precision_home[joint],
            )));
        }
    }
    Ok(())
}







/// Pick the network that holds an upright robot when no scripted move is active.
///
/// A lone sitstand network is a valid posture-only controller. Its zero posture flag is
/// the standing command; the `Sit::Sitting` branch above changes that flag to one.
///
/// `None` is a loaded set with no base network at all — a roulade or a kick on its own,
/// which is a legitimate way to run one scripted move against a robot somebody else is
/// holding up. The caller holds the home pose then. Asking for `Net::Walk` in that set is
/// what produced "inference failed: walking policy is not loaded" on every tick.
fn idle_net(
    has_velstand: bool,
    has_walking: bool,
    has_standing: bool,
    has_sitstand: bool,
    standing: bool,
) -> Option<Net> {
    if has_velstand {
        Some(Net::Velstand)
    } else if !has_walking && !has_standing && has_sitstand {
        Some(Net::SitStand)
    } else if standing {
        has_standing
            .then_some(Net::Stand)
            .or(has_walking.then_some(Net::Walk))
    } else {
        has_walking.then_some(Net::Walk)
    }
}

#[cfg(test)]
mod time_phase_tests {
    use super::*;

    fn started(duration: f64) -> ActiveSkill {
        ActiveSkill { index: 0, phase: SkillPhase::Holding, remaining: duration, completion_deadline: None, chain: 0.0 }
    }

    /// The window as `step` runs it: infer while time remains, then count one period down.
    fn run(duration: f64, period: f64, dt: f64) -> Vec<[f64; 3]> {
        let mut active = started(duration);
        let mut seen = Vec::new();
        while active.remaining > 0.0 {
            seen.push(active.time_phase(duration, period));
            active.remaining -= dt;
        }
        seen
    }

    #[test]
    fn a_clip_plays_one_period_in_control_ticks_and_ends() {
        let seen = run(3.0, 3.0, 0.02);
        assert!((150..=151).contains(&seen.len()), "{} ticks", seen.len());
        assert_eq!(seen[0], [1.0, 0.0, 0.0]);
        assert!((seen[75][0] + 1.0).abs() < 1e-9 && seen[75][1].abs() < 1e-9, "half way");
        let last = seen[149];
        assert!(last[0] > 0.99 && last[0] < 1.0 && last[1] < 0.0, "just before the period: {last:?}");
    }

    #[test]
    fn every_activation_starts_at_phase_zero() {
        let mut first = started(3.0);
        for _ in 0..40 {
            first.remaining -= 0.02;
        }
        assert_ne!(first.time_phase(3.0, 3.0), [1.0, 0.0, 0.0]);
        assert_eq!(started(3.0).time_phase(3.0, 3.0), [1.0, 0.0, 0.0]);
    }
}

#[cfg(test)]
mod skill_tests {
    use super::*;
    use duck_control::Sensors;
    use duck_control::policy::PolicyPaths;
    use std::path::Path;

    const PERIOD: Duration = Duration::from_millis(20);

    fn controller() -> Controller {
        let fixtures = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures");
        let base = fixtures.join("feedforward.onnx");
        let policy = Policy::load(&PolicyPaths {
            walk: Some(base.clone()),
            velstand: None,
            stand: Some(base.clone()),
            sitstand: Some(base.clone()),
            ground_pick: Some(base.clone()),
            skills: vec![fixtures.join("kick_completion.onnx"), base],
        }, 0.05).unwrap();
        let skills = SkillTuning {
            skills: vec![
                robotd_params::SkillDef { name: "kick".into(), duration: 0.5, ..Default::default() },
                robotd_params::SkillDef { name: "roll".into(), duration: 0.5, chain: true, ..Default::default() },
            ],
            ..Default::default()
        };
        Controller::new(policy, Tuning::default(), skills, [0.0; NUM_JOINTS], [0.0; NUM_JOINTS])
    }

    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn sit_toggle_waits_for_fresh_stable_seated_feedback() {
        let mut controller = controller();
        assert_eq!(controller.sit_toggle(), Ok("sit"));
        let mut sensors = Sensors::default();
        for _ in 0..150 {
            controller.observe_seat(Some(&sensors), PERIOD);
        }
        assert_eq!(controller.active_skill_name(), Some("sit_toggle"));
        assert!(controller.sit_toggle().is_err());
        sensors.positions[3] = 1.18;
        sensors.positions[13] = -1.17;
        sensors.imu.gravity[2] = 0.04;
        for _ in 0..20 {
            controller.observe_seat(Some(&sensors), PERIOD);
        }
        assert!(!controller.is_seated());
        sensors.imu.gravity[2] = -1.0;
        controller.stop_moves();
        assert!(!controller.busy());
        assert!(controller.is_sitting());
        assert!(!controller.is_seated());
        assert_eq!(
            controller.step_with_trace(&sensors, &Command::default(), false, PERIOD.as_secs_f64(), 1.0, None)
                .unwrap().label,
            "sit"
        );
        for _ in 0..14 {
            controller.observe_seat(Some(&sensors), PERIOD);
        }
        controller.observe_seat(None, PERIOD);
        for _ in 0..14 {
            controller.observe_seat(Some(&sensors), PERIOD);
        }
        assert!(controller.sit_toggle().is_err());
        controller.observe_seat(Some(&sensors), PERIOD);
        assert!(controller.is_seated());
        assert_eq!(controller.active_skill_name(), None);
        assert_eq!(controller.start_ground_pick(), Err("stand up before starting this skill"));
        assert_eq!(controller.active_skill_name(), None);
        assert_eq!(controller.sit_toggle(), Ok("stand"));
        assert_eq!(controller.start_ground_pick(), Err("a sit or stand transition is running"));
        controller.sit = Sit::Up;
        assert_eq!(controller.start_ground_pick(), Ok(()));
    }

    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn kick_timeout_does_not_extend_and_requires_fresh_upright_recovery() {
        let mut controller = controller();
        controller.sit_toggle().unwrap();
        assert!(controller.start_skill(0).is_err());
        controller.sit = Sit::Up;
        let before = Instant::now();
        assert_eq!(controller.start_skill(0), Ok(true));
        let deadline = controller.active.unwrap().completion_deadline.unwrap();
        assert!(deadline >= before + Duration::from_secs(5));
        assert!(deadline <= Instant::now() + Duration::from_secs(5));
        assert!(controller.start_skill(0).is_err());
        assert_eq!(controller.active.unwrap().completion_deadline, Some(deadline));
        assert_eq!(controller.expire_skill(deadline - PERIOD, [0.1; NUM_JOINTS]), None);
        assert_eq!(controller.expire_skill(deadline, [0.1; NUM_JOINTS]).as_deref(), Some("kick"));
        assert_eq!(controller.previous, Some([0.1; NUM_JOINTS]));
        assert_eq!(controller.active_skill_name(), None);
        assert!(controller.busy());
        assert!(controller.start_skill(1).is_err());
        assert!(controller.start_ground_pick().is_err());
        assert!(controller.sit_toggle().is_err());
        assert!(controller.start_precision(PrecisionAxis::X, 0.1, deadline).is_err());

        let imu = ImuData::default();
        for _ in 0..49 { controller.observe_skill_recovery(Some(&imu), PERIOD); }
        controller.observe_skill_recovery(None, PERIOD);
        for _ in 0..49 { controller.observe_skill_recovery(Some(&imu), PERIOD); }
        assert!(controller.skill_recovering());
        controller.observe_skill_recovery(Some(&imu), PERIOD);
        assert!(!controller.busy());

        assert_eq!(controller.start_skill(0), Ok(true));
        let deadline = controller.active.unwrap().completion_deadline.unwrap();
        controller.cancel_scripted_actions();
        assert_eq!(controller.expire_skill(deadline, [0.0; NUM_JOINTS]), None);
        assert!(!controller.skill_recovering());
    }

    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn measured_model_completion_hands_back_without_timing_out() {
        let mut controller = controller();
        assert_eq!(controller.start_skill(0), Ok(true));
        let deadline = controller.active.unwrap().completion_deadline.unwrap();
        let mut sensors = Sensors::default();
        let command = Command::default();
        let step = |controller: &mut Controller, sensors: &Sensors| {
            controller.step_with_trace(sensors, &command, false, PERIOD.as_secs_f64(), 1.0, None)
                .unwrap().label
        };
        for _ in 0..100 {
            assert_eq!(step(&mut controller, &sensors), "kick");
        }
        sensors.positions[2] = 0.3;
        assert_eq!(step(&mut controller, &sensors), "kick");
        sensors.positions[2] = 0.0;
        for _ in 0..49 {
            assert_eq!(step(&mut controller, &sensors), "kick");
        }
        assert_eq!(step(&mut controller, &sensors), "stand");
        assert_eq!(controller.active_skill_name(), None);
        assert_eq!(controller.expire_skill(deadline, sensors.positions), None);
        assert!(!controller.skill_recovering());

        assert_eq!(controller.start_skill(1), Ok(true));
        assert_eq!(controller.start_skill(1), Ok(false));
        assert_eq!(controller.expire_skill(deadline, sensors.positions), None);
        controller.active.as_mut().unwrap().remaining = 0.0;
        assert_eq!(step(&mut controller, &sensors), "roll");
    }
}

#[cfg(test)]
mod home_tests {
    use super::*;
    use duck_control::Sensors;
    use duck_control::model::MOUTH_INDEX;
    use duck_control::policy::PolicyPaths;
    use std::path::Path;

    #[test]
    fn rebasing_the_action_history_keeps_its_targets_in_place() {
        let from: [f64; NUM_JOINTS] = std::array::from_fn(|joint| 0.1 * joint as f64);
        let to: [f64; NUM_JOINTS] = std::array::from_fn(|joint| from[joint] + 0.05);
        let mut action = [0.25f32; ACTION_LEN];
        let before = Observation::scatter_action(&action);
        rebase_action(&mut action, &from, &to);
        let after = Observation::scatter_action(&action);
        for joint in (0..NUM_JOINTS).filter(|joint| *joint != MOUTH_INDEX) {
            assert!((from[joint] + before[joint] - (to[joint] + after[joint])).abs() < 1e-6);
        }
    }

    /// `feedforward.onnx` declares one standing pose and echoes the first observation slots;
    /// `other_home.onnx` declares that pose + 0.05 rad on every joint and echoes the
    /// joint-position block, so its action shows which reference the controller used.
    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn each_network_reads_and_commands_around_its_own_home_when_asked() {
        let fixtures = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures");
        let load = || Policy::load(&PolicyPaths {
            walk: None,
            velstand: None,
            stand: Some(fixtures.join("feedforward.onnx")),
            sitstand: Some(fixtures.join("other_home.onnx")),
            ground_pick: None,
            skills: vec![],
        }, 0.05).unwrap();

        // The default contract still refuses a set that mixes references.
        assert!(matches!(load().joint_home(), Err(PolicyError::JointContract(m)) if m.contains("different HOME")));

        let policy = load();
        let (home, net_homes) = policy.joint_homes().unwrap();
        let other = net_homes.iter().find(|(net, _)| *net == Net::SitStand).unwrap().1;
        assert!((other[0] - home[0] - 0.05).abs() < 1e-9);
        let tuning = Tuning { head_lowpass: None, legs_lowpass: None, ..Tuning::default() };
        let mut controller = Controller::new(policy, tuning, SkillTuning::default(), home, home)
            .with_net_homes(net_homes);
        let sensors = Sensors { positions: home, ..Sensors::default() };
        let mut trace = PolicyTrace::default();
        let step = |controller: &mut Controller, trace: &mut PolicyTrace| {
            controller.step_with_trace(&sensors, &Command::default(), false, 0.02, 1.0, Some(trace)).unwrap()
        };

        // Standing network, robot at its HOME: it observes zero joint offsets.
        assert_eq!(step(&mut controller, &mut trace).label, "stand");
        assert!(trace.observation[6..20].iter().all(|value| value.abs() < 1e-6));
        let stand_action = trace.action.unwrap();

        // Sit-stand network, same robot pose: it observes -0.05 on every joint, sees the
        // previous output shifted by the same amount, and its targets are built on its own HOME.
        controller.sit_toggle().unwrap();
        let sit = step(&mut controller, &mut trace);
        assert_eq!(sit.label, "sit");
        assert!(trace.observation[6..20].iter().all(|value| (value + 0.05).abs() < 1e-6));
        for (slot, previous) in stand_action.iter().enumerate() {
            assert!((trace.observation[34 + slot] - (previous - 0.05)).abs() < 1e-6);
        }
        // Its action is the echoed -0.05, so own HOME - 0.05 lands back on the measured pose.
        for joint in (0..NUM_JOINTS).filter(|joint| *joint != MOUTH_INDEX) {
            assert!((sit.targets[joint] - sensors.positions[joint]).abs() < 1e-6, "joint {joint}");
        }
    }

    #[test]
    #[ignore = "requires ONNX Runtime >= 1.23"]
    fn without_the_option_every_network_uses_the_shared_home() {
        let fixtures = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures");
        let base = fixtures.join("feedforward.onnx");
        let policy = Policy::load(&PolicyPaths {
            walk: None, velstand: None, stand: Some(base.clone()), sitstand: Some(base), ground_pick: None, skills: vec![],
        }, 0.05).unwrap();
        let home = policy.joint_home().unwrap();
        let mut controller = Controller::new(policy, Tuning::default(), SkillTuning::default(), home, home);
        assert_eq!(controller.home_of(Net::SitStand), home);
        let sensors = Sensors { positions: home, ..Sensors::default() };
        let mut trace = PolicyTrace::default();
        controller.step_with_trace(&sensors, &Command::default(), false, 0.02, 1.0, Some(&mut trace)).unwrap();
        let stand_action = trace.action.unwrap();
        controller.sit_toggle().unwrap();
        controller.step_with_trace(&sensors, &Command::default(), false, 0.02, 1.0, Some(&mut trace)).unwrap();
        // Same reference, so the history reaches the next network untouched.
        assert_eq!(&trace.observation[34..48], &stand_action[..]);
    }
}
