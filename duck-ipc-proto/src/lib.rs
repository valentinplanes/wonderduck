//! Newline-delimited JSON-RPC shared by WonderDuck services and local clients.

use serde::{Deserialize, Serialize};
use serde_json::Value;

pub const JSONRPC_VERSION: &str = "2.0";
/// Version 63 retires the upstream update, BLE provisioning, and demonstration methods.
pub const API_VERSION: u32 = 63;

#[cfg(test)]
mod withdrawal_tests {
    use super::*;

    #[test]
    fn retired_operations_are_rejected_before_dispatch() {
        for method in ["robot.setMode", "robot.chorale", "robot.theremin", "update.apply",
                       "account.login", "net.connect", "policy.search"] {
            let request: Request = serde_json::from_value(serde_json::json!({
                "jsonrpc": "2.0", "id": 1, "method": method, "params": {}
            })).unwrap();
            assert_eq!(request.as_call().unwrap_err().code, code::METHOD_NOT_FOUND, "{method}");
        }
        let request = Request::call(Id::Number(1), &Call::RobotMode);
        assert_eq!(request.as_call().unwrap(), Call::RobotMode);
        for call in [Call::RobotGetTofOffset, Call::RobotSetTofOffset(TofOffsetParams { offset_mm: -42 })] {
            assert_eq!(Request::call(Id::Number(1), &call).as_call().unwrap(), call);
        }
    }
}

/// Directory containing user-selected WAV clips on the robot.
pub const SOUND_CLIPS_DIR: &str = "/var/lib/robot/audio-clips";

pub const POLICY_OBS_LEN: usize = 61;

/// The action count, on the same footing as [`POLICY_OBS_LEN`]: fifteen servos, fourteen of them
/// driven by a policy.
pub const POLICY_ACTION_LEN: usize = 14;

pub mod socket {
    pub const ROBOT: &str = "/run/robotd.sock";
    /// `padd`'s raw input tap — [`super::method::PAD_INPUT`], and nothing else.
    ///
    /// Under `/run/padd/` because that is `padd`'s `RuntimeDirectory=`, which is the only place a
    /// process running under `ProtectSystem=strict` may create a file. systemd removes the
    /// directory when the unit stops, so a socket left behind cannot outlive the daemon that
    /// would have answered on it.
    pub const PAD: &str = "/run/padd/pad.sock";

    /// `tofd`'s depth stream — [`super::method::TOF_STREAM`], and nothing else.
    /// Under `/run/tofd/` for the same reason as the pad's: it is that unit's
    /// `RuntimeDirectory=`, so systemd removes the socket when the daemon stops.
    pub const TOF: &str = "/run/tofd/tof.sock";

    /// `mediad`'s on-demand raw-frame endpoint. It is local-only: a raw camera frame is for a
    /// recorder or perception process on the robot, not a multi-megabyte WebRTC control reply.
    pub const MEDIA: &str = "/run/mediad/media.sock";
}

pub fn identity_path(service: &str) -> std::path::PathBuf {
    runtime_root().join(service).join("identity.json")
}

/// Where the per-service runtime directories live: `/run`, unless `DUCK_RUNTIME_DIR` says otherwise.
///
/// Not a configuration knob for a robot — nothing on the board sets it. It exists so this is testable
/// at all, since a test cannot write to `/run`, and it is the same reason a daemon run by hand on a
/// laptop can publish an identity: `/run` is root-owned there too, and on macOS it does not exist.
pub fn runtime_root() -> std::path::PathBuf {
    std::env::var_os("DUCK_RUNTIME_DIR")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(|| std::path::PathBuf::from("/run"))
}

/// The robot's joint order, as every positional vector on the wire is indexed.
///
/// It lives here rather than in `duck_control::model` because it *is* protocol:
/// [`RobotState::joints`] and [`RobotState::targets`] are bare arrays of numbers, and a
/// client that cannot name index 3 cannot display them. `duck-control` re-exports this
/// table, so the wire order and the order the servos are driven in are one list, not two
/// that must be kept in step.
///
/// Left leg (5) · neck/head/mouth (5) · right leg (5).
pub const JOINT_NAMES: [&str; 15] = [
    "left_hip_yaw",
    "left_hip_roll",
    "left_hip_pitch",
    "left_knee",
    "left_ankle",
    "neck_pitch",
    "head_pitch",
    "head_yaw",
    "head_roll",
    "mouth",
    "right_hip_yaw",
    "right_hip_roll",
    "right_hip_pitch",
    "right_knee",
    "right_ankle",
];

/// Method names, as they go on the wire. Namespaced so a new namespace cannot collide
/// with `update.*`. [`Call`] is the typed form.
pub mod method {
    pub const HELLO: &str = "hello";

    /// One raw camera frame. `mediad` answers the JSON-RPC header, followed immediately by the
    /// bytes named in that header, on its local Unix socket.
    /// Deliberately not a `Call`: its binary tail must never enter Service/Lane routing
    /// or the WebRTC control datachannel. Local clients dial `socket::MEDIA` explicitly.
    pub const MEDIA_FRAME: &str = "media.frame";

    /// May the control loop be restarted right now?
    pub const ROBOT_SAFE_TO_RESTART: &str = "robot.safeToRestart";
    /// Did the robot come up correctly? The post-update health gate.
    pub const ROBOT_HEALTH: &str = "robot.health";
    /// Which model API version does this build implement?
    pub const ROBOT_MODEL_API: &str = "robot.modelApi";
    /// Register a human control source and manage its connection-bound lease.
    pub const ROBOT_HUMAN_CONTROL: &str = "robot.humanControl";
    /// Transfer the motor bus to a connection-bound maintenance session.
    pub const ROBOT_MAINTENANCE: &str = "robot.maintenance";

    /// Velocity twist. Continuous; send as a notification.
    pub const ROBOT_MOVE: &str = "robot.move";
    pub const ROBOT_MANUAL_SPEED: &str = "robot.manualSpeed";
    /// Start or cancel a precision movement. Discrete; send as a request.
    pub const ROBOT_PRECISION_MOVE: &str = "robot.precisionMove";
    /// Current single-zone distance and obstacle-assistance state.
    pub const ROBOT_OBSTACLE_STATUS: &str = "robot.obstacleStatus";
    /// Calibrate the single-zone distance against a known target distance.
    pub const ROBOT_CALIBRATE_TOF: &str = "robot.calibrateTof";
    pub const ROBOT_GET_TOF_OFFSET: &str = "robot.getTofOffset";
    pub const ROBOT_SET_TOF_OFFSET: &str = "robot.setTofOffset";
    /// Set the robot-wide obstacle-assistance setting.
    pub const ROBOT_SET_OBSTACLE: &str = "robot.setObstacle";
    /// Read the low-voltage protection settings.
    pub const ROBOT_LOW_VOLTAGE_STATUS: &str = "robot.lowVoltageStatus";
    pub const ROBOT_LOW_VOLTAGE_REARM: &str = "robot.lowVoltageRearm";
    /// Update the low-voltage protection settings.
    pub const ROBOT_SET_LOW_VOLTAGE: &str = "robot.setLowVoltage";
    /// Head joint targets. Continuous; send as a notification.
    pub const ROBOT_HEAD: &str = "robot.head";
    pub const ROBOT_HEAD_TRACKING: &str = "robot.headTracking";
    pub const ROBOT_MOTION_TRACKING: &str = "robot.motionTracking";
    pub const ROBOT_COORDINATED_TRACKING: &str = "robot.coordinatedTracking";
    pub const ROBOT_MAZE: &str = "robot.maze";
    /// Point the camera at a trunk-frame point; the daemon runs the gaze IK.
    /// Discrete; send as a request — the answer says what the head will do.
    pub const ROBOT_LOOK: &str = "robot.look";
    /// Stop moving — zero the velocity. Not "go limp".
    pub const ROBOT_STOP: &str = "robot.stop";
    /// Turn policy execution on or off.
    pub const ROBOT_ENABLE: &str = "robot.enable";

    // ── power to the joints ──────────────────────────────────────────────────
    //
    // The pair, and they are a pair: nothing else in this API turns the motors on or off.
    // `robot.enable` is about the *policy* — it can bring a limp robot up as a side effect of
    // being asked to drive, but "stand up" and "let go" are their own decisions and deserve
    // their own names.
    //
    // Both belong to `robotd` rather than to a subcommand, which is the point of adding them:
    // `robotd init` opens the motor bus itself, so it needs the daemon stopped, and two writers
    // on one UART corrupt each other's replies. The daemon owns the bus; ask the daemon.

    /// Power the joints at the current pose, or ramp to HOME when robotd uses --init-home.
    /// An already seated robot remains in its seat.
    ///
    /// Unlike [`ROBOT_ENABLE`], this does not start the policy.
    pub const ROBOT_INIT: &str = "robot.init";

    /// Gamepad Select. Initialize to HOME, enable the policy once ready, or disable it.
    pub const ROBOT_GAMEPAD_SELECT: &str = "robot.gamepadSelect";

    /// Cut power to the joints. **The robot will collapse** if nothing is holding it.
    ///
    /// Named `relax` rather than `limp` because `gain_limp` already means something else — the soft
    /// yield a fallen robot is commanded at, which keeps torque on. This is the register.
    pub const ROBOT_RELAX: &str = "robot.relax";

    /// Revoke active control and report the verified result of cutting joint torque.
    pub const ROBOT_EMERGENCY_RELAX: &str = "robot.emergencyRelax";

    /// Reboot servos: the REBOOT instruction, which clears a latched hardware error (overload,
    /// overheating, electrical shock) that otherwise holds torque off until the battery is pulled.
    /// Torque is cut on every joint first and the robot is back at limp afterwards, so `robot.init`
    /// or `robot.enable` brings it up from a known state. Discrete; send as a request.
    pub const ROBOT_REBOOT_MOTORS: &str = "robot.rebootMotors";

    /// Put the robot down for a rest. After the sitstand policy seats the robot, it plays
    /// the Studio rest action on HX, or eases into the rest pose on other buses. It then releases
    /// torque and stays powered on, ready for `robot.init`. Send as a request.
    pub const ROBOT_REST: &str = "robot.rest";

    // ── skills ───────────────────────────────────────────────────────────────
    //
    // One-shot scripted moves, ported from `microduck_runtime`. Each swaps a dedicated
    // policy in for a fixed window (or, for sit, until toggled back); the observation
    // layout is the same 61-D vector throughout, so a skill is a session choice plus a
    // command-block encoding, not a new contract.

    /// Run a one-shot skill, or toggle sit↔stand. Answered — a refusal names the
    /// scripted move already holding the robot.
    pub const ROBOT_DO: &str = "robot.do";
    /// Standing body pose: z / roll / pitch offsets. Continuous; send as a notification.
    ///
    /// `active: false` snaps the pose back to nominal — that is the prototype's B-button
    /// exit, which zeroes instantly rather than gliding.
    pub const ROBOT_POSE: &str = "robot.pose";
    /// Mouth opening, 0 (closed) to 1 (open). Continuous; send as a notification. The mouth
    /// is not part of any policy — this is the only thing that moves it.
    pub const ROBOT_MOUTH: &str = "robot.mouth";
    /// Analog gamepad R2 pressure for the UNO Q accessory servos.
    pub const ROBOT_ACCESSORY_TRIGGER: &str = "robot.accessoryTrigger";
    /// Select a fixed wing flap mode under a browser control lease.
    pub const ROBOT_WING_FLAP: &str = "robot.wingFlap";
    /// Play one of the robot's voice-bank sounds — chirp, greet, coo... `wheee` is the
    /// held ride: `hold: true` starts it and must keep arriving (a notification per tick,
    /// like the mouth) or the ride ends; `hold: false` releases it deliberately. The two
    /// endings differ: a deliberate release cuts the ride, a hold that stops arriving plays
    /// it out through its end segment.
    ///
    /// Refused, with a reason, by a robot that has no voice — audio disabled, or no bank
    /// rendered. Sounds are never refused for circumstance (a chirp out of a fallen robot
    /// is diagnostics, not danger), but "accepted" from a robot that cannot make a sound
    /// would make `robotctl quack` lie about which duck answered.
    pub const ROBOT_SOUND: &str = "robot.sound";
    /// Play a named WAV once or keep it looping while its hold is refreshed.
    pub const ROBOT_SOUND_CLIP: &str = "robot.soundClip";
    /// Sit down gracefully, then power the machine off. The prototype's Select long-press.
    pub const ROBOT_SHUTDOWN: &str = "robot.shutdown";
    /// Sit down gracefully, then reboot the host system.
    pub const ROBOT_REBOOT: &str = "robot.reboot";

    pub const ROBOT_MODE: &str = "robot.mode";

    /// What each policy slot is running, and where that file came from.
    ///
    /// Distinct from [`ROBOT_MODE`], which says which *set* of slots is in play. This says what
    /// is in them — and, when a load failed, what is in them instead of what was asked for.
    pub const ROBOT_POLICIES: &str = "robot.policies";

    /// Static coordinate frames and robot geometry for mappers.
    pub const ROBOT_MODEL: &str = "robot.model";

    /// Put a different `.onnx` in one slot, or drop an override and go back to the default.
    ///
    /// The reply confirms admission. Query [`ROBOT_POLICIES`] for the effective slot.
    pub const ROBOT_LOAD_POLICY: &str = "robot.loadPolicy";
    pub const ROBOT_MANAGED_MODELS: &str = "robot.managedModels";
    pub const ROBOT_APPLY_MODEL: &str = "robot.applyModel";
    pub const ROBOT_MODEL_UPDATE_STATUS: &str = "robot.modelUpdateStatus";

    /// Re-read every policy slot from disk, whatever the paths say.
    ///
    /// Distinct from [`ROBOT_LOAD_POLICY`] because the paths do not change: installing a newer
    /// official set swaps a symlink underneath them, so every slot still resolves to the same
    /// string and a load would correctly conclude there is nothing to do. This is how the thing
    /// that swapped the symlink says otherwise.
    pub const ROBOT_RELOAD_POLICIES: &str = "robot.reloadPolicies";

    /// Turn the connection into a stream of [`ROBOT_STATE`] notifications.
    pub const ROBOT_SUBSCRIBE: &str = "robot.subscribe";
    /// Server → client. Never carries an `id`.
    ///
    /// One stream for every consumer — `robotctl monitor`, a digital-twin viewer, later the
    /// app through `mediad`. It replaces the prototype's five bespoke channels: a 180-byte
    /// binary frame on 9870, JPEG on 9871, a UDP command socket on 9872, maploc on
    /// 9874/9875, and the web hub's `/state.json`. Adding a field there meant editing four
    /// places that could silently disagree; here it is one struct, and older clients ignore
    /// what they do not recognise.
    pub const ROBOT_STATE: &str = "robot.state";
    /// Independently sampled servo and IMU observations, available when requested on
    /// [`ROBOT_SUBSCRIBE`]. Never carries an `id`.
    pub const ROBOT_DEVICES: &str = "robot.devices";

    pub const PAD_BINDINGS: &str = "pad.bindings";
    pub const PAD_BIND: &str = "pad.bind";
    pub const ROBOT_SKILLS: &str = "robot.skills";
    pub const ROBOT_SET_SKILL: &str = "robot.setSkill";
    pub const ROBOT_REMOVE_SKILL: &str = "robot.removeSkill";

    pub const PAD_INPUT: &str = "pad.input";

    /// One report from the pad, pushed after [`PAD_INPUT`].
    pub const PAD_REPORT: &str = "pad.report";

    // ── tof.* ────────────────────────────────────────────────────────────────
    /// Subscribe to the head ToF sensor's depth frames, on [`super::socket::TOF`].
    ///
    /// **The one method in this namespace, and `tofd` answers it itself.** Like
    /// the pad tap, this is a sensor stream on the socket of the daemon that owns
    /// the sensor — `robotd` is not in the path, because nothing in the control
    /// loop reads depth and putting perception in front of it would be the
    /// coupling that splitting `mediad` off avoids.
    ///
    /// The answer describes the sensor (or says why there is none); frames then
    /// arrive as [`TOF_FRAME`] notifications until the connection closes.
    pub const TOF_STREAM: &str = "tof.stream";

    /// One 8×8 depth frame, pushed after [`TOF_STREAM`].
    pub const TOF_FRAME: &str = "tof.frame";

    /// Subscribe to the head IMU (BMI088 on the HAT, same I²C bus as the ToF). The answer
    /// describes the sensor, then [`HEAD_IMU_FRAME`] notifications arrive until the connection closes.
    pub const HEAD_IMU_STREAM: &str = "head_imu.stream";

    /// One head-IMU sample, pushed after [`HEAD_IMU_STREAM`].
    pub const HEAD_IMU_FRAME: &str = "head_imu.frame";
}

/// JSON-RPC error codes.
///
/// -32768..-32000 is spec-reserved; application errors use a private range. The
/// distinctions let a client act: retry on [`code::BUSY`], report "correctly refused" rather
/// than "something broke".
pub mod code {
    // Spec-reserved.
    pub const PARSE_ERROR: i32 = -32700;
    pub const INVALID_REQUEST: i32 = -32600;
    pub const METHOD_NOT_FOUND: i32 = -32601;
    pub const INVALID_PARAMS: i32 = -32602;
    pub const INTERNAL_ERROR: i32 = -32603;

    // Application-specific.
    pub const BUSY: i32 = 1;

    pub const PROTOCOL_MISMATCH: i32 = 3;
    pub const INCOMPATIBLE: i32 = 7;
    /// The caller may connect but may not perform this operation — "ask an
    /// administrator", not "something broke".
    pub const PERMISSION_DENIED: i32 = 14;
}

/// Reason in the `data` of a `media.frame` capture timeout error.
pub const MEDIA_FRAME_TIMEOUT: &str = "media_frame_timeout";

/// Request identifier. `None` on a [`Request`] makes it a notification.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(untagged)]
pub enum Id {
    Number(u64),
    Text(String),
}

// ── calls ────────────────────────────────────────────────────────────────────

/// A method together with its parameters.
///
/// Every request is built from one of these and read back as one, so a method can never be
/// paired with another method's parameters — the drift this crate exists to prevent.
#[derive(Debug, Clone, PartialEq)]
pub enum Call {
    /// Version handshake. The first call on a connection.
    Hello(HelloParams),

    // ── update.* ─────────────────────────────────────────────────────────────

    // ── robot.* ──────────────────────────────────────────────────────────────
    RobotSafeToRestart,
    RobotHealth,
    RobotModelApi,
    RobotHumanControl(HumanControlParams),
    RobotMaintenance(MaintenanceParams),

    // ── intents ──────────────────────────────────────────────────────────────
    /// Continuous. Send as a notification.
    RobotMove(MoveParams),
    RobotManualSpeed(ManualSpeedParams),
    /// Start or cancel a precision movement. Discrete; send as a request.
    RobotPrecisionMove(PrecisionMoveParams),
    RobotObstacleStatus,
    RobotCalibrateTof(TofCalibrationParams),
    RobotGetTofOffset,
    RobotSetTofOffset(TofOffsetParams),
    RobotSetObstacle(ObstacleParams),
    RobotLowVoltageStatus,
    RobotLowVoltageRearm,
    RobotSetLowVoltage(LowVoltageParams),
    /// Continuous. Send as a notification.
    RobotHead(HeadParams),
    RobotHeadTracking(HeadTrackingParams),
    RobotMotionTracking(MotionTrackingParams),
    RobotCoordinatedTracking(CoordinatedTrackingParams),
    RobotMaze(MazeParams),
    /// Discrete. Send as a request; the answer is [`LookResult`].
    RobotLook(LookParams),
    RobotStop,
    RobotEnable(EnableParams),
    /// Power the joints at the current pose, optionally ramp to HOME, or hold the seat.
    RobotInit,
    RobotGamepadSelect,
    /// Cut power to the joints. The robot collapses if nothing holds it.
    RobotRelax,
    /// Revoke control and wait for the torque-off result.
    RobotEmergencyRelax,
    /// Reboot servos (all of them, or the ids named), then limp. See [`method::ROBOT_REBOOT_MOTORS`].
    RobotRebootMotors(RebootMotorsParams),
    /// Sit, perform the rest movement, then release torque. See [`method::ROBOT_REST`].
    RobotRest,
    /// Run a one-shot skill, or toggle sit↔stand.
    RobotDo(DoParams),
    /// Standing body pose. Continuous. Send as a notification.
    RobotPose(PoseParams),
    /// Mouth opening. Continuous. Send as a notification.
    RobotMouth(MouthParams),
    RobotAccessoryTrigger(AccessoryTriggerParams),
    RobotWingFlap(WingFlapParams),
    /// Play a voice-bank sound.
    RobotSound(SoundParams),
    /// Play a named user clip once or while held.
    RobotSoundClip(SoundClipParams),
    /// Sit down, then power the machine off.
    RobotShutdown,
    /// Sit down, then reboot the host system.
    RobotReboot,

    RobotMode,
    /// What each policy slot runs; see [`method::ROBOT_POLICIES`].
    RobotPolicies,
    /// Static robot geometry for a mapper; see [`method::ROBOT_MODEL`].
    RobotModel,
    /// Load one slot, or reset it; see [`method::ROBOT_LOAD_POLICY`].
    RobotLoadPolicy(LoadPolicyParams),
    RobotManagedModels,
    RobotApplyModel(ApplyModelParams),
    RobotModelUpdateStatus(ModelUpdateStatusParams),
    /// Re-read every slot from disk; see [`method::ROBOT_RELOAD_POLICIES`].
    RobotReloadPolicies,



    RobotSubscribe(SubscribeParams),


    // ── pad.* ────────────────────────────────────────────────────────────────
    PadBindings,
    PadBind(PadBindParams),
    RobotSkills,
    RobotSetSkill(SkillParams),
    RobotRemoveSkill(SkillNameParams),

    PadInput,
    /// Subscribe to the ToF depth stream. Answered by `tofd`.
    TofStream,
    /// Subscribe to the head IMU (BMI088 on the HAT); see [`method::HEAD_IMU_STREAM`].
    HeadImuStream,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Service {
    /// `robotd` — the control loop.
    Robot,
    /// `padd` — the raw gamepad input stream.
    Pad,
    /// `tofd` — the depth stream.
    Tof,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Lane {
    /// Answers as fast as the daemon can look something up.
    Prompt,
    /// Seconds: a read that goes to the network or sweeps a radio.
    Slow,
    /// Never answers. The service writes notifications until the peer goes away.
    Stream,
}

impl Call {
    /// The wire method name.
    pub fn method(&self) -> &'static str {
        match self {
            Call::Hello(_) => method::HELLO,
            Call::RobotSafeToRestart => method::ROBOT_SAFE_TO_RESTART,
            Call::RobotHealth => method::ROBOT_HEALTH,
            Call::RobotModelApi => method::ROBOT_MODEL_API,
            Call::RobotHumanControl(_) => method::ROBOT_HUMAN_CONTROL,
            Call::RobotMaintenance(_) => method::ROBOT_MAINTENANCE,
            Call::RobotMove(_) => method::ROBOT_MOVE,
            Call::RobotManualSpeed(_) => method::ROBOT_MANUAL_SPEED,
            Call::RobotPrecisionMove(_) => method::ROBOT_PRECISION_MOVE,
            Call::RobotObstacleStatus => method::ROBOT_OBSTACLE_STATUS,
            Call::RobotCalibrateTof(_) => method::ROBOT_CALIBRATE_TOF,
            Call::RobotGetTofOffset => method::ROBOT_GET_TOF_OFFSET,
            Call::RobotSetTofOffset(_) => method::ROBOT_SET_TOF_OFFSET,
            Call::RobotSetObstacle(_) => method::ROBOT_SET_OBSTACLE,
            Call::RobotLowVoltageStatus => method::ROBOT_LOW_VOLTAGE_STATUS,
            Call::RobotLowVoltageRearm => method::ROBOT_LOW_VOLTAGE_REARM,
            Call::RobotSetLowVoltage(_) => method::ROBOT_SET_LOW_VOLTAGE,
            Call::RobotHead(_) => method::ROBOT_HEAD,
            Call::RobotHeadTracking(_) => method::ROBOT_HEAD_TRACKING,
            Call::RobotMotionTracking(_) => method::ROBOT_MOTION_TRACKING,
            Call::RobotCoordinatedTracking(_) => method::ROBOT_COORDINATED_TRACKING,
            Call::RobotMaze(_) => method::ROBOT_MAZE,
            Call::RobotLook(_) => method::ROBOT_LOOK,
            Call::RobotStop => method::ROBOT_STOP,
            Call::RobotEnable(_) => method::ROBOT_ENABLE,
            Call::RobotInit => method::ROBOT_INIT,
            Call::RobotGamepadSelect => method::ROBOT_GAMEPAD_SELECT,
            Call::RobotRelax => method::ROBOT_RELAX,
            Call::RobotEmergencyRelax => method::ROBOT_EMERGENCY_RELAX,
            Call::RobotRebootMotors(_) => method::ROBOT_REBOOT_MOTORS,
            Call::RobotRest => method::ROBOT_REST,
            Call::RobotDo(_) => method::ROBOT_DO,
            Call::RobotPose(_) => method::ROBOT_POSE,
            Call::RobotMouth(_) => method::ROBOT_MOUTH,
            Call::RobotAccessoryTrigger(_) => method::ROBOT_ACCESSORY_TRIGGER,
            Call::RobotWingFlap(_) => method::ROBOT_WING_FLAP,
            Call::RobotSound(_) => method::ROBOT_SOUND,
            Call::RobotSoundClip(_) => method::ROBOT_SOUND_CLIP,
            Call::RobotShutdown => method::ROBOT_SHUTDOWN,
            Call::RobotReboot => method::ROBOT_REBOOT,
            Call::RobotMode => method::ROBOT_MODE,
            Call::RobotPolicies => method::ROBOT_POLICIES,
            Call::RobotModel => method::ROBOT_MODEL,
            Call::RobotLoadPolicy(_) => method::ROBOT_LOAD_POLICY,
            Call::RobotManagedModels => method::ROBOT_MANAGED_MODELS,
            Call::RobotApplyModel(_) => method::ROBOT_APPLY_MODEL,
            Call::RobotModelUpdateStatus(_) => method::ROBOT_MODEL_UPDATE_STATUS,
            Call::RobotReloadPolicies => method::ROBOT_RELOAD_POLICIES,
            Call::RobotSubscribe(_) => method::ROBOT_SUBSCRIBE,
            Call::PadBindings => method::PAD_BINDINGS,
            Call::PadBind(_) => method::PAD_BIND,
            Call::RobotSkills => method::ROBOT_SKILLS,
            Call::RobotSetSkill(_) => method::ROBOT_SET_SKILL,
            Call::RobotRemoveSkill(_) => method::ROBOT_REMOVE_SKILL,
            Call::PadInput => method::PAD_INPUT,
            Call::TofStream => method::TOF_STREAM,
            Call::HeadImuStream => method::HEAD_IMU_STREAM,
        }
    }

    pub fn destination(&self) -> (Service, Lane) {
        use Lane::*;
        use Service::*;
        match self {
            Call::Hello(_) => (Robot, Prompt),

            Call::RobotSafeToRestart
            | Call::RobotHealth
            | Call::RobotModelApi
            | Call::RobotHumanControl(_)
            | Call::RobotMaintenance(_)
            | Call::RobotPolicies
            | Call::RobotManagedModels
            | Call::RobotModelUpdateStatus(_)
            | Call::RobotModel
            | Call::RobotMode
            | Call::RobotManualSpeed(_)
            | Call::RobotObstacleStatus
            | Call::RobotCalibrateTof(_)
            | Call::RobotGetTofOffset
            | Call::RobotSetTofOffset(_)
            | Call::RobotLowVoltageStatus
            | Call::RobotLowVoltageRearm => (Robot, Prompt),

            Call::RobotMove(_)
            | Call::RobotPrecisionMove(_)
            | Call::RobotSetObstacle(_)
            | Call::RobotSetLowVoltage(_)
            | Call::RobotHead(_)
            | Call::RobotHeadTracking(_)
            | Call::RobotMotionTracking(_)
            | Call::RobotCoordinatedTracking(_)
            | Call::RobotMaze(_)
            | Call::RobotLook(_)
            | Call::RobotStop
            | Call::RobotEnable(_)
            | Call::RobotInit
            | Call::RobotGamepadSelect
            | Call::RobotRelax
            | Call::RobotEmergencyRelax
            | Call::RobotRebootMotors(_)
            | Call::RobotRest
            | Call::RobotDo(_)
            | Call::RobotPose(_)
            | Call::RobotMouth(_)
            | Call::RobotAccessoryTrigger(_)
            | Call::RobotWingFlap(_)
            | Call::RobotSound(_)
            | Call::RobotSoundClip(_)
            | Call::RobotLoadPolicy(_)
            | Call::RobotApplyModel(_)
            | Call::RobotReloadPolicies
            | Call::RobotShutdown
            | Call::RobotReboot => (Robot, Prompt),
            Call::RobotSubscribe(_) => (Robot, Stream),

            Call::PadBindings | Call::PadBind(_) => (Robot, Prompt),

            Call::RobotSkills | Call::RobotSetSkill(_) | Call::RobotRemoveSkill(_) => (Robot, Slow),

            Call::PadInput => (Pad, Stream),
            Call::TofStream => (Tof, Stream),
            Call::HeadImuStream => (Tof, Stream),
        }
    }

    /// Parameters as they go on the wire. Methods that take none send `{}`, so every
    /// request has the same shape.
    fn params(&self) -> Value {
        fn encode(params: &impl Serialize) -> Value {
            // Plain structs of strings, bools, ints and versions: this cannot fail.
            serde_json::to_value(params).unwrap_or(Value::Null)
        }
        match self {
            Call::Hello(p) => encode(p),
            Call::RobotMove(p) => encode(p),
            Call::RobotManualSpeed(p) => encode(p),
            Call::RobotPrecisionMove(p) => encode(p),
            Call::RobotHumanControl(p) => encode(p),
            Call::RobotMaintenance(p) => encode(p),
            Call::RobotSetObstacle(p) => encode(p),
            Call::RobotCalibrateTof(p) => encode(p),
            Call::RobotSetTofOffset(p) => encode(p),
            Call::RobotSetLowVoltage(p) => encode(p),
            Call::RobotHead(p) => encode(p),
            Call::RobotHeadTracking(p) => encode(p),
            Call::RobotMotionTracking(p) => encode(p),
            Call::RobotCoordinatedTracking(p) => encode(p),
            Call::RobotMaze(p) => encode(p),
            Call::RobotLook(p) => encode(p),
            Call::RobotEnable(p) => encode(p),
            Call::RobotDo(p) => encode(p),
            Call::RobotRebootMotors(p) => encode(p),
            Call::RobotPose(p) => encode(p),
            Call::RobotMouth(p) => encode(p),
            Call::RobotAccessoryTrigger(p) => encode(p),
            Call::RobotWingFlap(p) => encode(p),
            Call::RobotLoadPolicy(p) => encode(p),
            Call::RobotApplyModel(p) => encode(p),
            Call::RobotModelUpdateStatus(p) => encode(p),
            Call::RobotSound(p) => encode(p),
            Call::RobotSoundClip(p) => encode(p),
            Call::RobotSubscribe(p) => encode(p),
            Call::PadBind(p) => encode(p),
            Call::RobotSetSkill(p) => encode(p),
            Call::RobotRemoveSkill(p) => encode(p),
            Call::RobotSafeToRestart
            | Call::RobotHealth
            | Call::RobotModelApi
            | Call::RobotStop
            | Call::RobotObstacleStatus
            | Call::RobotGetTofOffset
            | Call::RobotLowVoltageStatus
            | Call::RobotLowVoltageRearm
            | Call::RobotInit
            | Call::RobotGamepadSelect
            | Call::RobotRelax
            | Call::RobotEmergencyRelax
            | Call::RobotRest
            | Call::RobotShutdown
            | Call::RobotReboot
            | Call::RobotPolicies
            | Call::RobotManagedModels
            | Call::RobotModel
            | Call::RobotReloadPolicies
            | Call::RobotMode => Value::Object(serde_json::Map::new()),
            Call::PadBindings
            | Call::RobotSkills
            | Call::PadInput
            | Call::TofStream
            | Call::HeadImuStream => Value::Object(serde_json::Map::new()),
        }
    }

    /// Decode a method name and parameters as they arrived.
    ///
    /// The two failures stay apart because a caller acts on them differently: an unknown
    /// method is [`code::METHOD_NOT_FOUND`], parameters that do not fit are
    /// [`code::INVALID_PARAMS`]. Methods taking no parameters ignore whatever arrived.
    fn parse(method_name: &str, params: Option<&Value>) -> Result<Self, Error> {
        fn decode<T: for<'de> Deserialize<'de>>(params: Option<&Value>) -> Result<T, Error> {
            serde_json::from_value(params.cloned().unwrap_or(Value::Null))
                .map_err(|e| Error::new(code::INVALID_PARAMS, e.to_string()))
        }

        Ok(match method_name {
            method::HELLO => Call::Hello(decode(params)?),
            method::ROBOT_SAFE_TO_RESTART => Call::RobotSafeToRestart,
            method::ROBOT_HEALTH => Call::RobotHealth,
            method::ROBOT_MODEL_API => Call::RobotModelApi,
            method::ROBOT_HUMAN_CONTROL => Call::RobotHumanControl(decode(params)?),
            method::ROBOT_MAINTENANCE => Call::RobotMaintenance(decode(params)?),
            method::ROBOT_MOVE => Call::RobotMove(decode(params)?),
            method::ROBOT_MANUAL_SPEED => Call::RobotManualSpeed(decode(params)?),
            method::ROBOT_PRECISION_MOVE => Call::RobotPrecisionMove(decode(params)?),
            method::ROBOT_OBSTACLE_STATUS => Call::RobotObstacleStatus,
            method::ROBOT_CALIBRATE_TOF => Call::RobotCalibrateTof(decode(params)?),
            method::ROBOT_GET_TOF_OFFSET => Call::RobotGetTofOffset,
            method::ROBOT_SET_TOF_OFFSET => Call::RobotSetTofOffset(decode(params)?),
            method::ROBOT_SET_OBSTACLE => Call::RobotSetObstacle(decode(params)?),
            method::ROBOT_LOW_VOLTAGE_STATUS => Call::RobotLowVoltageStatus,
            method::ROBOT_LOW_VOLTAGE_REARM => Call::RobotLowVoltageRearm,
            method::ROBOT_SET_LOW_VOLTAGE => Call::RobotSetLowVoltage(decode(params)?),
            method::ROBOT_HEAD => Call::RobotHead(decode(params)?),
            method::ROBOT_HEAD_TRACKING => Call::RobotHeadTracking(decode(params)?),
            method::ROBOT_MOTION_TRACKING => Call::RobotMotionTracking(decode(params)?),
            method::ROBOT_COORDINATED_TRACKING => Call::RobotCoordinatedTracking(decode(params)?),
            method::ROBOT_MAZE => Call::RobotMaze(decode(params)?),
            method::ROBOT_LOOK => Call::RobotLook(decode(params)?),
            method::ROBOT_STOP => Call::RobotStop,
            method::ROBOT_ENABLE => Call::RobotEnable(decode(params)?),
            method::ROBOT_INIT => Call::RobotInit,
            method::ROBOT_GAMEPAD_SELECT => Call::RobotGamepadSelect,
            method::ROBOT_RELAX => Call::RobotRelax,
            method::ROBOT_EMERGENCY_RELAX => Call::RobotEmergencyRelax,
            method::ROBOT_REBOOT_MOTORS => Call::RobotRebootMotors(decode(params)?),
            method::ROBOT_REST => Call::RobotRest,
            method::ROBOT_DO => Call::RobotDo(decode(params)?),
            method::ROBOT_POSE => Call::RobotPose(decode(params)?),
            method::ROBOT_MOUTH => Call::RobotMouth(decode(params)?),
            method::ROBOT_ACCESSORY_TRIGGER => Call::RobotAccessoryTrigger(decode(params)?),
            method::ROBOT_WING_FLAP => Call::RobotWingFlap(decode(params)?),
            method::ROBOT_SOUND => Call::RobotSound(decode(params)?),
            method::ROBOT_SOUND_CLIP => Call::RobotSoundClip(decode(params)?),
            method::ROBOT_SHUTDOWN => Call::RobotShutdown,
            method::ROBOT_REBOOT => Call::RobotReboot,
            method::ROBOT_MODE => Call::RobotMode,
            method::ROBOT_POLICIES => Call::RobotPolicies,
            method::ROBOT_MODEL => Call::RobotModel,
            method::ROBOT_LOAD_POLICY => Call::RobotLoadPolicy(decode(params)?),
            method::ROBOT_MANAGED_MODELS => Call::RobotManagedModels,
            method::ROBOT_APPLY_MODEL => Call::RobotApplyModel(decode(params)?),
            method::ROBOT_MODEL_UPDATE_STATUS => Call::RobotModelUpdateStatus(decode(params)?),
            method::ROBOT_RELOAD_POLICIES => Call::RobotReloadPolicies,
            method::ROBOT_SUBSCRIBE => Call::RobotSubscribe(decode(params)?),
            // The only method here whose parameters are *all* optional, so an absent `params`
            // member has to mean "defaults" rather than a parse error: `{"method":"pad.pair"}` is
            // the everyday call, and a hand-written client will send exactly that. Every other
            // method either needs its parameters or takes none at all, which is why this is one
            // line here rather than a change to `decode`.
            method::PAD_BINDINGS => Call::PadBindings,
            method::PAD_BIND => Call::PadBind(decode(params)?),
            method::ROBOT_SKILLS => Call::RobotSkills,
            method::ROBOT_SET_SKILL => Call::RobotSetSkill(decode(params)?),
            method::ROBOT_REMOVE_SKILL => Call::RobotRemoveSkill(decode(params)?),
            method::PAD_INPUT => Call::PadInput,
            method::TOF_STREAM => Call::TofStream,
            method::HEAD_IMU_STREAM => Call::HeadImuStream,
            other => {
                return Err(Error::new(
                    code::METHOD_NOT_FOUND,
                    format!("unknown method {other:?}"),
                ));
            }
        })
    }
}

// ── envelopes ────────────────────────────────────────────────────────────────

/// A request or a notification, as it appears on the wire.
///
/// Wire request. Use [`Self::call`] and [`Self::as_call`] for typed operations.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Request {
    pub jsonrpc: String,
    /// Absent on a notification.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub id: Option<Id>,
    pub method: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub params: Option<Value>,
}

impl Request {
    pub fn call(id: Id, call: &Call) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: Some(id),
            method: call.method().to_owned(),
            params: Some(call.params()),
        }
    }

    /// A call sent as a notification: no `id`, so no response is expected.
    ///
    /// This is how continuous intents travel. At 50 Hz a reply per message would be pure
    /// overhead, and there is nothing useful to say about a velocity that is superseded
    /// 20 ms later. Discrete intents use [`Self::call`] instead, because "refused, and here
    /// is why" is an answer the caller needs.
    pub fn notify(call: &Call) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: call.method().to_owned(),
            params: Some(call.params()),
        }
    }

    /// A robot-state notification: no `id`, so no response is expected.
    pub fn notify_state(state: &RobotState) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: method::ROBOT_STATE.to_owned(),
            params: Some(serde_json::to_value(state).unwrap_or(Value::Null)),
        }
    }

    /// Read a robot-state notification back.
    pub fn as_state(&self) -> Option<RobotState> {
        if self.method != method::ROBOT_STATE {
            return None;
        }
        serde_json::from_value(self.params.clone()?).ok()
    }

    /// An opt-in device observation, independent of complete control snapshots.
    pub fn notify_devices(devices: &DeviceObservation) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: method::ROBOT_DEVICES.to_owned(),
            params: Some(serde_json::to_value(devices).unwrap_or(Value::Null)),
        }
    }

    pub fn as_devices(&self) -> Option<DeviceObservation> {
        if self.method != method::ROBOT_DEVICES {
            return None;
        }
        serde_json::from_value(self.params.clone()?).ok()
    }

    /// A raw-pad notification: no `id`, so no response is expected.
    pub fn notify_pad_report(report: &PadReport) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: method::PAD_REPORT.to_owned(),
            params: Some(serde_json::to_value(report).unwrap_or(Value::Null)),
        }
    }

    /// Read a raw-pad notification back.
    pub fn as_pad_report(&self) -> Option<PadReport> {
        if self.method != method::PAD_REPORT {
            return None;
        }
        serde_json::from_value(self.params.clone()?).ok()
    }

    /// A depth-frame notification: no `id`, so no response is expected.
    pub fn notify_tof_frame(frame: &TofFrame) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: method::TOF_FRAME.to_owned(),
            params: Some(serde_json::to_value(frame).unwrap_or(Value::Null)),
        }
    }

    /// Read a depth-frame notification back.
    pub fn as_tof_frame(&self) -> Option<TofFrame> {
        if self.method != method::TOF_FRAME {
            return None;
        }
        serde_json::from_value(self.params.clone()?).ok()
    }

    /// A head-IMU sample notification: no `id`.
    pub fn notify_head_imu_frame(frame: &HeadImuFrame) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id: None,
            method: method::HEAD_IMU_FRAME.to_owned(),
            params: Some(serde_json::to_value(frame).unwrap_or(Value::Null)),
        }
    }

    /// Read a head-IMU notification back.
    pub fn as_head_imu_frame(&self) -> Option<HeadImuFrame> {
        if self.method != method::HEAD_IMU_FRAME {
            return None;
        }
        serde_json::from_value(self.params.clone()?).ok()
    }

    pub fn is_notification(&self) -> bool {
        self.id.is_none()
    }

    /// The typed call, or the error to answer with.
    pub fn as_call(&self) -> Result<Call, Error> {
        Call::parse(&self.method, self.params.as_ref())
    }

}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Response {
    pub jsonrpc: String,
    /// `None` when the request could not be parsed well enough to recover an id.
    pub id: Option<Id>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub result: Option<Value>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<Error>,
}

impl Response {
    /// A success response.
    ///
    /// A result that cannot be serialised becomes an [`code::INTERNAL_ERROR`] response:
    /// visibly wrong, rather than a silent `null` the client would read as an answer.
    pub fn ok(id: Option<Id>, result: &impl Serialize) -> Self {
        match serde_json::to_value(result) {
            Ok(value) => Self {
                jsonrpc: JSONRPC_VERSION.to_owned(),
                id,
                result: Some(value),
                error: None,
            },
            Err(e) => Self::err(id, Error::new(code::INTERNAL_ERROR, e.to_string())),
        }
    }

    pub fn err(id: Option<Id>, error: Error) -> Self {
        Self {
            jsonrpc: JSONRPC_VERSION.to_owned(),
            id,
            result: None,
            error: Some(error),
        }
    }

    pub fn result_as<T: for<'de> Deserialize<'de>>(&self) -> Result<T, serde_json::Error> {
        serde_json::from_value(self.result.clone().unwrap_or(Value::Null))
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Error {
    pub code: i32,
    /// Displayable in the app. Specific enough to diagnose from a support ticket.
    pub message: String,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub data: Option<Value>,
}

impl Error {
    pub fn new(code: i32, message: impl Into<String>) -> Self {
        Self {
            code,
            message: message.into(),
            data: None,
        }
    }
}

impl std::fmt::Display for Error {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "[{}] {}", self.code, self.message)
    }
}

impl std::error::Error for Error {}

// ── params ───────────────────────────────────────────────────────────────────

/// Every params type below denies unknown fields, and this is the one place that is worth saying
/// why rather than repeating it fourteen times.
///
/// `serde` ignores what it does not know, so without this a client from another release can send a
/// member that changes what a call *means* and be told nothing: v7's `ApplyOptions::from_dir` is the
/// worked example — a daemon that ignores it installs from its configured source while the operator
/// believes they are sideloading a directory. Refusing it names the member, on the one call that
/// cannot be served, which is what [`API_VERSION`]'s handshake gate was standing in for until it was
/// removed for firing on every other call too.
///
/// The robot-intent types (`MoveParams`, `HeadParams`, …) had it from the start; the updater and
/// config ones did not, because the gate was covering for them.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HelloParams {
    pub api_version: u32,
}

/// A human input source, bound to a single IPC connection at registration.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HumanControlSource {
    Gamepad,
    Web,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HumanControlAction {
    Register,
    Acquire,
    /// Reacquire only if no other connection currently owns control.
    AcquireIfFree,
    Refresh,
    Release,
    Abandon,
    /// Block manual movement while this local connection holds a page lease.
    BlockManual,
    /// Release only this connection's page lease.
    UnblockManual,
    /// Prevent new movement while this connection displays device status.
    BlockStatus,
    /// Release this connection's device-status movement guard.
    UnblockStatus,
    /// Keep motion blocked while a page hands status ownership to maintenance.
    BlockMaintenanceTransition,
    /// Release this connection's maintenance transition guard.
    UnblockMaintenanceTransition,
    /// Stop autonomous motion and return the head to physical Home while retaining the web lease.
    PersonFollowHome,
    /// Return the two head joints to physical Home under the current manual control lease.
    CenterHead,
    Status,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HumanControlParams {
    pub action: HumanControlAction,
    pub source: HumanControlSource,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HumanControlResult {
    pub accepted: bool,
    pub owner: Option<HumanControlSource>,
    pub reason: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MaintenanceAction {
    Acquire,
    /// Acquire maintenance after a completed partial torque release, with the
    /// walking control interlock still latched.
    AcquirePartial,
    /// Stop the walking policy before handing the bus to device-status sampling.
    AcquireStatus,
    /// Mark a status read pending before sending it to the shared bus.
    StatusReadBegin,
    /// Confirm receipt of the complete matching reply.
    StatusReadComplete,
    /// A timeout is not confirmation and must leave the read pending.
    StatusReadTimeout,
    /// The exclusive maintenance owner is about to change a servo's motion or torque.
    InvalidateRest,
    Release,
    Status,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MaintenanceParams {
    pub action: MaintenanceAction,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub read_id: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub read_address: Option<u8>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub read_length: Option<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MaintenanceResult {
    pub accepted: bool,
    pub phase: String,
    pub reason: Option<String>,
    /// Length selected for the independent MCU status read, distinct from control reads.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub status_imu_length: Option<u8>,
}

// ── intent parameters ────────────────────────────────────────────────────────
//
// **Units and frame, stated once so no consumer has to rediscover them.** Everything is
// radians and radians per second, in the robot's trunk frame, right-handed: `x` forward,
// `y` left, `z` up. Positive `vyaw` turns left.
//
// This paragraph is load-bearing. The prototype accumulated
// `--laser-track-yaw-sign`, `--laser-track-pitch-sign`, `--laser-fk-pitch-sign`,
// `--laser-fk-neck-sign` and `--imu-z-rotation-deg` precisely because the convention was
// never written down, so every new consumer determined it empirically and disagreed.
// Fixing it in the protocol deletes that entire category of flag.

/// Velocity twist. Continuous intent — see [`method::ROBOT_MOVE`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MoveParams {
    /// Forward, m/s.
    pub vx: f64,
    /// Left, m/s.
    pub vy: f64,
    /// Yaw rate, rad/s, positive turns left.
    pub vyaw: f64,
}

/// The shared speed ceilings for operator-driven motion, in m/s and rad/s.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ManualSpeed {
    pub linear: f64,
    pub turn: f64,
}

/// With no limits supplied, read the current ceilings.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct ManualSpeedParams {
    pub limits: Option<ManualSpeed>,
    pub debug: Option<bool>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ManualSpeedResult {
    pub limits: Option<ManualSpeed>,
    pub linear_max: f64,
    pub lateral_max: f64,
    pub turn_max: f64,
    pub debug: bool,
}

/// Axis for a precision movement in the robot's trunk frame.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PrecisionAxis {
    X,
    Y,
    Yaw,
}

/// Start or cancel a precision movement — see [`method::ROBOT_PRECISION_MOVE`].
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
#[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
pub enum PrecisionMoveParams {
    /// Signed displacement in metres for x/y, or radians for yaw.
    Start { axis: PrecisionAxis, value: f64 },
    Cancel,
    Status,
}

impl<'de> Deserialize<'de> for PrecisionMoveParams {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        // An internally tagged unit variant ignores extra fields, so decode cancel as an empty
        // struct variant to enforce the same strictness as start.
        #[derive(Deserialize)]
        #[serde(tag = "action", rename_all = "snake_case", deny_unknown_fields)]
        enum StrictParams {
            Start { axis: PrecisionAxis, value: f64 },
            Cancel {},
            Status {},
        }

        struct ParamsVisitor;

        impl<'de> serde::de::Visitor<'de> for ParamsVisitor {
            type Value = PrecisionMoveParams;

            fn expecting(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                formatter.write_str("a precision movement parameter object")
            }

            fn visit_map<M: serde::de::MapAccess<'de>>(
                self,
                map: M,
            ) -> Result<Self::Value, M::Error> {
                let params =
                    StrictParams::deserialize(serde::de::value::MapAccessDeserializer::new(map))?;
                Ok(match params {
                    StrictParams::Start { axis, value } => {
                        PrecisionMoveParams::Start { axis, value }
                    }
                    StrictParams::Cancel {} => PrecisionMoveParams::Cancel,
                    StrictParams::Status {} => PrecisionMoveParams::Status,
                })
            }
        }

        deserializer.deserialize_map(ParamsVisitor)
    }
}

impl PrecisionMoveParams {
    /// Whether a movement is finite before and after conversion to `f32`.
    /// Conversion rounds normally, including rounding very small nonzero values to zero.
    pub fn valid(&self) -> bool {
        match self {
            Self::Start { value, .. } => value.is_finite() && (*value as f32).is_finite(),
            Self::Cancel | Self::Status => true,
        }
    }
}

/// Whether the most recent accepted precision movement is queued or still driving.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct PrecisionStatus {
    pub active: bool,
}

/// Robot-wide obstacle assistance, reset to defaults when robotd restarts.
pub const OBSTACLE_MIN_THRESHOLD_MM: u32 = 100;
pub const OBSTACLE_MAX_THRESHOLD_MM: u32 = 2000;
pub const OBSTACLE_MAX_CLEAR_DELAY_MS: u32 = 5000;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ObstacleParams {
    pub enabled: bool,
    pub threshold_mm: u32,
    pub clear_delay_ms: u32,
}

impl Default for ObstacleParams {
    fn default() -> Self {
        Self { enabled: false, threshold_mm: 500, clear_delay_ms: 200 }
    }
}

/// Status of the latest single-zone reading. OutOfRange describes the numeric reading,
/// not a verified physical target distance; Unknown also covers stale data.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DistanceSensorStatus {
    #[default]
    Unknown,
    Unavailable,
    Error,
    Filtering,
    Invalid,
    OutOfRange,
    Valid,
}

/// Distance is absent when the sensor is unavailable, invalid or stale.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct ObstacleStatus {
    pub distance_mm: Option<u32>,
    pub sensor_status: DistanceSensorStatus,
    pub enabled: bool,
    pub threshold_mm: u32,
    pub clear_delay_ms: u32,
    pub active: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TofCalibrationParams {
    pub reference_mm: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TofOffsetParams {
    pub offset_mm: i32,
}

pub const LOW_VOLTAGE_MIN_THRESHOLD_V: f64 = 5.0;
pub const LOW_VOLTAGE_MAX_THRESHOLD_V: f64 = 12.0;
pub const LOW_VOLTAGE_MIN_DURATION_S: u64 = 1;
pub const LOW_VOLTAGE_MAX_DURATION_S: u64 = 600;

/// Robot-wide low-voltage protection settings.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LowVoltageParams {
    pub threshold_v: f64,
    pub duration_s: u64,
}

/// The interlock was cleared and the control session was revoked. Physical
/// input clients must require a new neutral observation before reacquiring.
pub const LOW_VOLTAGE_REARMED: &str = "low_voltage_rearmed";

impl Default for LowVoltageParams {
    fn default() -> Self {
        Self { threshold_v: 7.0, duration_s: 30 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LowVoltageStatus {
    pub settings: LowVoltageParams,
    /// Fresh minimum servo voltage used by the protection monitor, if available.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub voltage_v: Option<f64>,
    /// Continuous time below the threshold; absent when normal or not sampled recently.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub low_for_ms: Option<u64>,
    /// Audible low-voltage warning, after one second of continuous low voltage.
    #[serde(default)]
    pub warning_active: bool,
    /// Latched once the protection has requested its sit-and-release sequence.
    #[serde(default)]
    pub triggered: bool,
}

/// Head joint targets, radians. Continuous intent — see [`method::ROBOT_HEAD`].
///
/// Joint-space rather than a gaze direction. Both forms are wanted eventually and both will
/// be exposed; this is the one the gamepad and calibration produce, and it is what the
/// policy's observation actually carries, so it is the one that exists first.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct HeadParams {
    pub neck_pitch: f64,
    pub head_pitch: f64,
    pub head_yaw: f64,
    pub head_roll: f64,
    /// Optional HX encoder targets for head pitch (ID 31) and yaw (ID 32).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub raw_position: Option<[u16; 2]>,
}

/// End an autonomous session after this long without its client heartbeat.
pub const AUTONOMOUS_SESSION_TIMEOUT: std::time::Duration = std::time::Duration::from_secs(1);

/// Session-bound movement tracking. Target is horizontal offset and image-area fraction.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MotionTrackingAction {
    Start,
    Update,
    Stop,
}

/// Default head tracking target in the fixed 320×180 image coordinates.
pub const HEAD_TRACKING_DEFAULT_POINT: [f64; 2] = [160.0, 90.0];

pub fn valid_tracking_image_point(point: [f64; 2]) -> bool {
    (0.0..=320.0).contains(&point[0]) && (0.0..=180.0).contains(&point[1])
}

/// Safe raw encoder travel for commanded ID 31 positions.
pub const HEAD_PITCH_POSITION_RANGE: std::ops::RangeInclusive<u16> = 1100..=2300;

/// Session-bound head tracking. Coordinates are image offsets in [-1, 1].
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HeadTrackingParams {
    pub action: MotionTrackingAction,
    pub target: Option<[f64; 2]>,
    /// Optional raw ID 31 target while positioning before visual tracking.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pitch_position: Option<u16>,
    /// Pitch and yaw deadzones as fractions of image height and width.
    pub deadzone: [f64; 2],
    /// Pitch and yaw gains, each ordered as proportional, integral, derivative.
    pub gains: [[f64; 3]; 2],
}

impl HeadTrackingParams {
    pub fn valid(&self) -> bool {
        self.target.is_none_or(|target| target.iter().all(|value| value.is_finite() && value.abs() <= 1.0))
            && self.pitch_position.is_none_or(|value| HEAD_PITCH_POSITION_RANGE.contains(&value) && self.target.is_none())
            && self.deadzone.iter().all(|value| value.is_finite() && *value >= 0.0)
            && self.gains.iter().all(|axis| axis.iter().all(|value| value.is_finite()))
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MotionTrackingParams {
    pub action: MotionTrackingAction,
    /// Optional raw head pitch on start, or a replacement pitch while following a line.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub initial_pitch: Option<u16>,
    /// Horizontal offset and relative area. For line following the second value
    /// is the upright image width divided by its height.
    pub target: Option<[f64; 2]>,
    /// Fixed forward velocity in m/s for line following.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub line_speed: Option<f64>,
    /// Desired horizontal line position in the upright 320px reference image.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub line_target_x: Option<f64>,
    pub reference_area: f64,
    /// Relative area error and horizontal error as fractions of image width.
    pub deadzone: [f64; 2],
    /// Forward and yaw gains, each ordered as proportional, integral, derivative.
    pub gains: [[f64; 3]; 2],
}

/// A detection in the upright display image, stamped by the media process.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VisualTrackingTarget {
    pub point: [f64; 2],
    pub area: f64,
    /// Rounded detection-box area in pixels, when supplied by object detection.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub area_px: Option<u64>,
    pub captured_at_unix_us: u64,
}

/// Camera geometry in the raw, unrotated frame.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TrackingCamera {
    pub width: u32,
    pub height: u32,
    pub rotate: u16,
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    /// OpenCV order: k1, k2, p1, p2, k3.
    pub distortion: [f64; 5],
}

impl TrackingCamera {
    pub fn valid(&self) -> bool {
        self.width > 0 && self.height > 0 && matches!(self.rotate, 0 | 90 | 180 | 270)
            && self.fx.is_finite() && self.fx > 0.0 && self.fy.is_finite() && self.fy > 0.0
            && self.cx.is_finite() && self.cy.is_finite()
            && self.distortion.iter().all(|value| value.is_finite())
    }
}

pub const COORDINATED_TRACKING_DEFAULT_FINAL_POINT: [f64; 2] = [180.0, 150.0];
pub const COORDINATED_TRACKING_DEFAULT_FINAL_TOLERANCE: [f64; 2] = [10.0, 10.0];
pub const COORDINATED_TRACKING_DEFAULT_ARRIVAL_DELAY_S: f64 = 1.0;
pub const COORDINATED_TRACKING_DEFAULT_FINAL_LINEAR_LIMIT: f64 = 0.1;

/// An optional mouth position and the time taken to reach it.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TimedMouthPosition {
    pub enabled: bool,
    /// Existing mouth opening fraction: 0 is closed, 1 is fully open.
    pub open: f64,
    pub duration_s: f64,
}

impl Default for TimedMouthPosition {
    fn default() -> Self { Self { enabled: false, open: 0.0, duration_s: 0.5 } }
}

impl TimedMouthPosition {
    pub fn valid(self) -> bool {
        self.open.is_finite() && (0.0..=1.0).contains(&self.open)
            && self.duration_s.is_finite() && self.duration_s >= 0.0
    }
}

/// A single sample and head and body settings for coordinated tracking.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CoordinatedTrackingParams {
    pub action: MotionTrackingAction,
    /// Optional raw head pitch on start, or a replacement pitch during person or head-only tracking.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub initial_pitch: Option<u16>,
    pub target: Option<VisualTrackingTarget>,
    pub camera: Option<TrackingCamera>,
    /// Head pitch and yaw deadzones, as image proportions.
    pub head_deadzone: [f64; 2],
    /// Head pitch and yaw PID gains.
    pub head_gains: [[f64; 3]; 2],
    /// Optional head aiming point in 320×180 image coordinates.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub head_target_point: Option<[f64; 2]>,
    /// Approach-stage forward, lateral, and yaw gains.
    pub body_gains: [f64; 3],
    /// Final-alignment forward, lateral, and yaw gains, in the same units as body_gains.
    pub final_body_gains: [f64; 3],
    /// Optional approach-stage linear speed cap in m/s; None uses the existing motion limits.
    pub approach_linear_limit: Option<f64>,
    /// Final-alignment forward and backward speed cap in m/s.
    pub final_linear_limit: f64,
    /// Final-alignment lateral speed cap in m/s.
    pub final_lateral_limit: f64,
    /// Destination [x, y] in the fixed upright 320x180 image coordinate system.
    pub final_point: [f64; 2],
    /// Arrival tolerances [x, y] in the fixed upright 320x180 image coordinate system, in pixels.
    pub final_tolerance: [f64; 2],
    /// Continuous following stops when the box reaches this pixel area and the point is in the window.
    /// None selects the ordinary staged target-tracking behavior.
    pub stop_area_px: Option<u64>,
    /// Half-width of the pixel-area following deadzone, in pixels squared.
    pub stop_area_deadzone_px: u64,
    /// Legacy wire field for interoperability with older daemons.
    #[serde(default)]
    pub stop_distance_mm: Option<u32>,
    /// Legacy wire field for interoperability with older daemons.
    #[serde(default)]
    pub stop_distance_deadzone_mm: u32,
    /// Arrival delay in seconds.
    pub arrival_delay_s: f64,
    /// Exact robot.do skill name to run on arrival; empty means no skill.
    pub arrival_skill: String,
    /// Mouth positions before and after the arrival action.
    pub mouth_before: TimedMouthPosition,
    pub mouth_after: TimedMouthPosition,
    /// The second pickup and carry configuration, entered after the first arrival action.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pickup_after: Option<Box<CoordinatedTrackingParams>>,
}

impl CoordinatedTrackingParams {
    /// Head-only tracking uses no body gains or arrival actions.
    pub fn head_only(&self) -> bool {
        self.stop_area_px.is_none()
            && self.body_gains == [0.0; 3]
            && self.final_body_gains == [0.0; 3]
            && self.arrival_skill.is_empty()
            && !self.mouth_before.enabled
            && !self.mouth_after.enabled
    }

    pub fn valid(&self) -> bool {
        self.initial_pitch.is_none_or(|value| HEAD_PITCH_POSITION_RANGE.contains(&value)
            && (self.action == MotionTrackingAction::Start
                || (self.action == MotionTrackingAction::Update && (self.stop_area_px.is_some() || self.head_only()))))
            && self.camera.is_none_or(|camera| camera.valid())
            && self.target.is_none_or(|target| {
                self.camera.is_some()
                    && target.point.iter().all(|value| value.is_finite() && value.abs() <= 1.0)
                    && target.area.is_finite() && (0.0..=1.0).contains(&target.area)
                    && target.area > 0.0 && target.captured_at_unix_us > 0
                    && (self.stop_area_px.is_none() || target.area_px.is_some())
            })
            && self.stop_area_px.is_none_or(|area| area > 0)
            && self.head_deadzone.iter().all(|value| value.is_finite() && *value >= 0.0)
            && self.head_gains.iter().flatten().all(|value| value.is_finite())
            && self.head_target_point.is_none_or(valid_tracking_image_point)
            && self.body_gains.iter().all(|value| value.is_finite())
            && self.final_body_gains.iter().all(|value| value.is_finite())
            && self.approach_linear_limit.is_none_or(|value| value.is_finite() && value >= 0.0)
            && self.final_linear_limit.is_finite() && self.final_linear_limit >= 0.0
            && self.final_lateral_limit.is_finite() && self.final_lateral_limit >= 0.0
            && valid_tracking_image_point(self.final_point)
            && self.final_tolerance.iter().all(|value| value.is_finite() && *value >= 0.0)
            && self.arrival_delay_s.is_finite() && self.arrival_delay_s >= 0.0
            && self.mouth_before.valid() && self.mouth_after.valid()
            && self.pickup_after.as_ref().is_none_or(|after| self.stop_area_px.is_none()
                && (self.action != MotionTrackingAction::Start || !self.arrival_skill.is_empty())
                && after.pickup_after.is_none()
                && after.action == MotionTrackingAction::Start && after.stop_area_px.is_none()
                && after.target.is_none() && after.camera.is_none() && after.valid())
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MazeParams {
    pub action: MotionTrackingAction,
    pub threshold_mm: u32,
    /// Maximum desired head-yaw change in degrees per control cycle; zero holds.
    pub head_step_deg: f64,
    pub settle_ms: u64,
    pub sample_ms: u64,
    /// Continuous measured head-arrival time before resuming body motion.
    pub restore_ms: u64,
    /// Initial continuous body turn before awaiting a fresh clear ToF reading.
    pub turn_initial_ms: u64,
    /// Continuous tail after clearance; shared by left, right, and blocked turns.
    pub turn_final_ms: u64,
    pub linear_speed: f64,
    pub angular_speed: f64,
}

impl MazeParams {
    pub fn valid(&self) -> bool {
        self.threshold_mm > 0 && self.head_step_deg.is_finite() && self.head_step_deg >= 0.0
            && self.linear_speed.is_finite() && self.linear_speed >= 0.0
            && self.angular_speed.is_finite() && self.angular_speed >= 0.0
    }
}

impl MotionTrackingParams {
    pub fn valid(&self) -> bool {
        self.initial_pitch.is_none_or(|value| HEAD_PITCH_POSITION_RANGE.contains(&value)
            && (self.action == MotionTrackingAction::Start
                || (self.action == MotionTrackingAction::Update && self.line_speed.is_some())))
            && self.line_speed.is_none_or(|value| (0.0..=0.4).contains(&value))
            && self.line_target_x.is_none_or(|x| self.line_speed.is_some() && (0.0..=320.0).contains(&x))
            && self.reference_area.is_finite() && (0.0..=1.0).contains(&self.reference_area)
            && self.reference_area > 0.0
            && self.target.is_none_or(|[x, secondary]| x.abs() <= 1.0 && secondary > 0.0
                && if self.line_speed.is_some() { secondary.is_finite() } else { secondary <= 1.0 })
            && self.deadzone.iter().all(|value| value.is_finite() && *value >= 0.0)
            && self.gains.iter().all(|axis| axis.iter()
                .all(|value| value.is_finite() && (0.0..=10.0).contains(value)))
    }
}

/// A point to look at, trunk frame, metres — see [`method::ROBOT_LOOK`]. The gaze form
/// [`HeadParams`]' doc promised: the daemon solves the IK against its own MJCF model, so a
/// client never has to know which way a positive head_yaw turns.
///
/// `neck_pitch` is posture, not aim — the IK holds it and aims around it. Defaults to 0.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LookParams {
    /// Forward of the trunk origin.
    pub x: f64,
    /// Left of it.
    pub y: f64,
    /// Above it. NOTE: trunk frame, not floor — the floor is about 0.12 m below.
    pub z: f64,
    pub neck_pitch: f64,
}

/// Answer to [`Call::RobotLook`]: the joints the head was sent to.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LookResult {
    /// What was handed to the same path `robot.head` feeds — resend these to hold the gaze.
    pub head: HeadParams,
    /// The point is beyond the head's reach (travel limits, or the gimbal geometry near
    /// ±90° yaw); the joints are the closest gaze, not a lock.
    pub clamped: bool,
}

pub mod mouth_gesture;
pub mod mouth_audio;

/// A voice-bank tag — what kind of sound, not which file: the robot picks a random
/// variant per play, which is what keeps the duck from sounding like a stuck recording.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SoundTag {
    /// Sharp honk.
    Alarm,
    /// Wake-up quack (sometimes a double "wak-wak").
    Greet,
    /// Rising question.
    Inquire,
    /// Low "tock" — the goodbye before power-off.
    Peck,
    /// The mouth-trigger quack. `robotctl quack` plays this.
    Chirp,
    /// Drowsy, breathy — the petting response.
    Coo,
    /// The held joy ride: start → loop while held → end.
    Wheee,
    /// A random mouth sound from the robot’s prompt sounds.
    Mouth,
    /// Mood calls: the same voice, coloured by arousal and valence.
    Happy,
    Excited,
    Content,
    Curious,
    Surprised,
    Sad,
    Annoyed,
    Sleepy,
    /// Wordless babble with a statement's melody.
    Babble,
    /// Wordless babble that rises like a question.
    BabbleAsk,
    /// Wordless babble with an exclamation's arch.
    BabbleExclaim,
}

impl SoundTag {
    /// The voice-bank directory name.
    pub fn as_str(&self) -> &'static str {
        match self {
            SoundTag::Alarm => "alarm",
            SoundTag::Greet => "greet",
            SoundTag::Inquire => "inquire",
            SoundTag::Peck => "peck",
            SoundTag::Chirp => "chirp",
            SoundTag::Coo => "coo",
            SoundTag::Wheee => "wheee",
            SoundTag::Mouth => "mouth",
            SoundTag::Happy => "happy",
            SoundTag::Excited => "excited",
            SoundTag::Content => "content",
            SoundTag::Curious => "curious",
            SoundTag::Surprised => "surprised",
            SoundTag::Sad => "sad",
            SoundTag::Annoyed => "annoyed",
            SoundTag::Sleepy => "sleepy",
            SoundTag::Babble => "babble",
            SoundTag::BabbleAsk => "babble_ask",
            SoundTag::BabbleExclaim => "babble_exclaim",
        }
    }
}

/// See [`method::ROBOT_SOUND`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SoundParams {
    pub tag: SoundTag,
    /// Omit for one-shot sounds, including [`SoundTag::Mouth`].
    /// For [`SoundTag::Wheee`], true or omission starts the ride and false releases it.
    /// Held sounds expire when their refreshes stop.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hold: Option<bool>,
}

/// A WAV clip's file stem, with optional hold semantics.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SoundClipParams {
    /// Filename inside [`SOUND_CLIPS_DIR`], without the `.wav` suffix.
    pub name: String,
    /// `None` plays once; `true` holds a loop; `false` releases this clip's loop.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hold: Option<bool>,
}

impl SoundClipParams {
    /// Names are single filename components, never paths.
    pub fn valid(&self) -> bool {
        !self.name.is_empty()
            && self.name != "."
            && self.name != ".."
            && !self.name.chars().any(|c| matches!(c, '/' | '\\' | '\0'))
    }
}

/// The one-shot skills, plus the sit↔stand toggle. See [`method::ROBOT_DO`].
///
/// An enum rather than a free string so a typo is [`code::INVALID_PARAMS`] at the door,
/// not a silently ignored request.
/// Which one-shot skill to run, for [`Call::RobotDo`].
///
/// **A name, not an enumeration.** It was five variants — ground pick, the two kicks, the sit
/// toggle and roulade — each of which needed a `Net`, a config slot and a branch in the control
/// loop before a robot could do it. A robot's skills are now a list in its config, so what a
/// client may ask for is whatever that robot has, and `robot.subscribe`'s acknowledgement is
/// where a client learns the names rather than assuming them.
///
/// The five above are still the names a stock robot answers to. An unknown one is refused with
/// the list it does know, which is the same shape as a bad policy slot.
pub type Skill = String;

/// Which servos [`method::ROBOT_REBOOT_MOTORS`] reboots. Empty means every servo.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct RebootMotorsParams {
    pub ids: Vec<u8>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct DoParams {
    pub skill: Skill,
}

/// Standing body pose offsets. Continuous intent — see [`method::ROBOT_POSE`].
///
/// The trained ranges are small: z −0.025..+0.010 m, roll and pitch ±0.26 rad. The robot
/// clamps nothing here — out-of-distribution values just produce a policy leaning on inputs
/// it never saw, so the client should stay inside them.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct PoseParams {
    /// Height offset, metres. Negative crouches.
    pub z: f64,
    pub roll: f64,
    pub pitch: f64,
    /// While true the pose targets above are glided toward; `false` snaps the body back to
    /// nominal at once, which is the prototype's B-button exit.
    pub active: bool,
}

impl Default for PoseParams {
    fn default() -> Self {
        Self {
            z: 0.0,
            roll: 0.0,
            pitch: 0.0,
            active: true,
        }
    }
}

/// Mouth opening. Continuous intent — see [`method::ROBOT_MOUTH`].
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct MouthParams {
    /// 0 closed, 1 fully open. Clamped by the robot.
    pub open: f64,
    /// Request another mouth sound when playback becomes idle while this intent is refreshed.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub repeat_sound: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AccessoryTriggerParams {
    /// Released at 0, fully pressed at 100.
    pub pressure: u8,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum WingFlapMode {
    #[default]
    Off,
    Slow,
    Fast,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WingFlapParams {
    pub mode: WingFlapMode,
    /// Travel time for one opening or closing movement. Omit for the mode default.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub duration_ms: Option<u16>,
}

impl WingFlapParams {
    pub const MIN_MS: u16 = 100;
    pub const MAX_MS: u16 = 800;
    pub const SLOW_MS: u16 = 300;
    pub const FAST_MS: u16 = 100;

    pub fn travel_time_ms(self) -> Option<u16> {
        let default = match self.mode {
            WingFlapMode::Off => return None,
            WingFlapMode::Slow => Self::SLOW_MS,
            WingFlapMode::Fast => Self::FAST_MS,
        };
        Some(self.duration_ms.unwrap_or(default).clamp(Self::MIN_MS, Self::MAX_MS))
    }
}

/// Answer to [`Call::RobotMode`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct ModeResult {

    pub mode: String,
}

/// Which slot to change, and to what, for [`Call::RobotLoadPolicy`].
///
/// The two `Option`s mirror the config key this ends up writing: `[policy] walk` is an
/// `Option<PathBuf>` where unset means "resolve this slot's default for the current mode", so
/// clearing an override and asking for the default are the same operation on the wire as they
/// are on disk.
///
/// | `slot` | `path` | means |
/// |---|---|---|
/// | `Some` | `Some` | run this file in this slot |
/// | `Some` | `None` | drop this slot's override, back to the default |
/// | `None` | `None` | drop every override — "put it all back" |
/// | `None` | `Some` | refused; there is no such thing as loading one file into every slot |
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct LoadPolicyParams {
    /// The policy slot to replace or reset. The controller validates its name.
    pub slot: Option<String>,
    /// The `.onnx` to run. Absolute — the daemon resolves nothing relative, because its working
    /// directory is not the caller's and a path that meant one file to each would be worse than
    /// a refusal.
    pub path: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ApplyModelParams {
    pub id: String,
    pub path: String,
    pub expected_sha256: String,
    pub candidate_sha256: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ModelUpdateStatusParams {
    pub operation_id: String,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ManagedModel {
    pub id: String,
    pub path: String,
    pub sha256: String,
    pub active: bool,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ManagedModelsResult {
    pub enabled: bool,
    pub models: Vec<ManagedModel>,
    #[serde(default)]
    pub supports_custom_models: bool,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub empty_slots: Vec<String>,
}

pub fn is_custom_model_id(id: &str) -> bool {
    id.strip_prefix("custom_").is_some_and(|digest| {
        digest.len() == 32 && digest.bytes().all(|b| b.is_ascii_digit() || (b'a'..=b'f').contains(&b))
    })
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ApplyModelResult {
    pub accepted: bool,
    pub operation_id: Option<String>,
    pub reason: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ModelUpdateResult {
    pub operation_id: String,
    pub state: String,
    pub error: Option<String>,
}

/// Progress of the robot's rest request, including the final servo reboot.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RestPhase {
    Idle,
    Resting,
    Rested,
    Failed,
}

/// Answer to [`Call::RobotPolicies`] — what is actually loaded, not what was configured.
///
/// The distinction is the point. A slot whose override failed to load reports the file it fell
/// back to in `path` and says why in `error`, so "I loaded a policy and the robot did not
/// change" has an answer that does not require reading the journal.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PoliciesResult {

    pub mode: String,
    /// Whether policies are loaded at all (`[policy] enabled`). False is a legitimate bench
    /// configuration, not a fault — the slots below then say what *would* load, and nothing is
    /// running. Without this a client cannot tell a deliberately quiet robot from a broken one.
    pub enabled: bool,
    /// One entry per slot this build has, including the empty ones.
    pub slots: Vec<PolicySlot>,
    /// The one-shot skills this robot has, in priority order — the names `robot.do` answers to.
    ///
    /// **A client cannot offer a "bow" button without knowing the robot has a bow.** Which skills
    /// exist is config now, so there is no list to compile in; the other place it is published is
    /// `robot.subscribe`'s acknowledgement, and that is a 50 Hz stream — the wrong thing to open
    /// over BLE to answer a question asked once. Here it rides the read a client already makes to
    /// show what is loaded.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skills: Vec<String>,
    /// A one-shot skill that is currently executing.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub active_skill: Option<String>,
    /// Most recent skill timeout, identified once per daemon session.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub last_skill_timeout: Option<SkillTimeout>,
    /// Whether the robot has reached its home pose, or `None` from a robot too old to say.
    ///
    /// **A skill is refused while this is false, and the refusal expires on its own.** That makes
    /// it unlike every other reason `robot.do` says no: "press Start on the pad" is true until a
    /// human acts, "no skill named …" is true until the config changes, and this one is true for
    /// about a second. A client cannot tell them apart from `accepted: false` and a sentence, and
    /// a client that just installed a policy is the one most likely to meet it — `robot.setSkill`
    /// triggers a reload, a reload sends the robot home, and the `robot.do` that follows is
    /// refused because of the call before it.
    ///
    /// Published here rather than on the 50 Hz stream for the reason `skills` is: it answers a
    /// question asked once, on the read a client already makes.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub homed: Option<bool>,

    /// Actual rest progress; absent when the daemon does not report it. (v59)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub rest_phase: Option<RestPhase>,
    /// Runtime policy enable intent, distinct from the static `enabled` configuration. (v59)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motion_enabled: Option<bool>,

    /// Whether the duck is parked in its seat, or `None` from a robot too old to say.
    ///
    /// **"Stand up" is two different calls, and this is how a client tells which.** A duck on its
    /// feet comes up with `robot.init`. A duck in its seat is held there by the `sit_toggle` latch,
    /// which the daemon drives itself — `init` argues with that rather than winning, and what ends
    /// a sit is `robot.do sit_toggle`. A client that guessed would sit a standing duck down every
    /// other press.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub sitting: Option<bool>,

    /// Why the last policy change failed, when it was not a change to one slot.
    ///
    /// **A slot's failure is reported on the slot**; this is for the two that name none — a
    /// reload and a whole-robot reset — where the answer would otherwise be a log line on the
    /// robot and silence on the wire. `robot.setSkill` accepts and then triggers a reload, so
    /// without this a client is told a skill was added and discovers it was not by pressing the
    /// button.
    ///
    /// Cleared by the next change that succeeds. The robot is running the policy it had
    /// throughout — a failed change swaps nothing — so this is *degraded*, never unhealthy.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub change_error: Option<String>,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SkillTimeout {
    pub sequence: u64,
    pub skill: String,
}

/// One policy slot's state, for [`PoliciesResult`].
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct PolicySlot {
    /// `"walk"`, `"stand"`, …
    pub slot: String,

    pub path: Option<String>,
    /// `"official"`, `"community"` or `"local"`. Absent when the slot is empty.
    ///
    /// A string rather than an enum so a client that predates an origin reports it verbatim
    /// instead of failing to parse a robot's answer about what it is running.
    pub origin: Option<String>,
    /// Whether config overrides this slot, as opposed to it resolving to the mode's default.
    pub overridden: bool,
    /// Why this slot is not running what was asked of it. Set when an override failed to load
    /// and the default was used instead; `path` then names what is actually running.
    pub error: Option<String>,
}

/// How often a subscriber wants [`method::ROBOT_STATE`].
///
/// Decimation is per-subscriber and happens server-side, so a dashboard asking for 10 Hz
/// costs the robot a tenth of what a digital twin asking for 50 Hz does — and neither can
/// slow the control loop, which publishes into a bounded buffer and never waits.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct SubscribeParams {
    /// Absent means every tick.
    pub hz: Option<u32>,
    /// Also receive [`method::ROBOT_DEVICES`], independently of complete control frames.
    pub devices: bool,
}

/// Partial hardware observations. Each device's timestamp and validity stand alone.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct DeviceObservation {
    pub servos: Vec<ServoObservation>,
    /// Read-only observations for detected servos outside the robot's joints.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub optional_servos: Vec<ServoObservation>,
    pub imu: ImuObservation,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bus_error: Option<String>,
}

/// One servo's most recent individual read attempt.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ServoObservation {
    pub id: u8,
    /// Monotonic receipt time of a successful sample, absent on failure.
    pub t_ns: Option<u64>,
    /// Monotonic completion time of the most recent attempt, even if it failed.
    pub observed_t_ns: Option<u64>,
    pub valid: bool,
    pub raw: Option<u16>,
    pub speed_rad_s: Option<f64>,
    pub load_percent: Option<f64>,
    pub voltage: Option<f64>,
    pub temperature: Option<f64>,
    /// Raw torque-enable register from this servo's individual status read.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub torque: Option<u8>,
    pub packet_status: Option<u8>,
    pub register_status: Option<u8>,
    pub moving: Option<bool>,
    pub error: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error_code: Option<ServoObservationError>,
    /// Read once per device-status subscription, independently from live feedback.
    pub configuration: Option<ServoConfiguration>,
    pub configuration_error: Option<String>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ServoObservationError {
    Timeout,
    NotConnected,
    Communication,
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ServoConfiguration {
    pub firmware_version: [u8; 2],
    pub servo_version: [u8; 2],
    /// Position gains in P, I, D order.
    pub position_pid: [u8; 3],
    pub overtemperature_c: u8,
    pub minimum_starting_torque: u16,
}

/// The control IMU's most recent independent read attempt.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
pub struct ImuObservation {
    /// Monotonic acquisition time of a successful sample, absent on failure.
    pub t_ns: Option<u64>,
    /// Monotonic completion time of the most recent attempt, even if it failed.
    pub observed_t_ns: Option<u64>,
    pub valid: bool,
    pub quaternion_wxyz: Option<[f64; 4]>,
    pub gyro_rad_s: Option<[f64; 3]>,
    pub gravity: Option<[f64; 3]>,
    pub error: Option<String>,
    /// Optional sensor-frame values sampled separately during a status scan.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub raw_sample: Option<RawImuObservation>,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RawImuObservation {
    pub t_ns: u64,
    pub sequence: u32,
    pub raw_g: [f64; 3],
    pub corrected_g: [f64; 3],
    pub gyro_rad_s: [f64; 3],
    pub raw_gyro_rad_s: [f64; 3],
    pub ready: bool,
    pub accel_calibrated: bool,
    pub gyro_calibrated: bool,
}

/// Answer to [`Call::RobotSubscribe`].
///
/// Carries what is **constant for the life of the process** — which policy this `robotd` is
/// running — so a client can name it without the per-tick frame repeating it fifty times a
/// second. [`RobotState::policy`] says which policy *drove this tick* (`walk`, `stand`,
/// `held`); this says which network that is, which is the question anyone comparing two
/// gaits is actually asking.
///
/// `accepted` keeps the shape [`IntentResult`] had here, so a client reading only that field
/// is unaffected.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct SubscribeResult {
    pub accepted: bool,
    /// Walking policy, as a file name rather than a path: the directory is the release
    /// directory, which `robotctl version` already reports, and the file name is the part
    /// that differs between two builds someone is comparing.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub walk: Option<String>,
    /// Standing policy, when one is configured. Without it the walking policy runs at every
    /// velocity — a real configuration, and one worth being able to see.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub stand: Option<String>,
    /// Why nothing is driving, when nothing is: the policy is disabled in params, or it was
    /// wanted and could not be loaded. Those are different situations — the first is a
    /// legitimate bench configuration, the second is a robot that should be rolled back —
    /// and both are invisible in a stream whose `policy` field just says `held`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unavailable: Option<String>,
    /// The skill networks this process loaded, as file names, same reasoning as `walk`.
    /// Absent means that skill is not available on this robot.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sitstand: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ground_pick: Option<String>,
    /// The configurable one-shot skills this robot has, in priority order, and the names
    /// `robot.do` answers to. A list rather than a field per skill, because which skills a robot
    /// has is now config: a client learns them here instead of assuming five.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skills: Vec<String>,
}

/// Whether the policy should run. Discrete intent — see [`method::ROBOT_ENABLE`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct EnableParams {
    pub on: bool,
    /// Flip the robot's current state instead of setting `on` (which is then ignored).
    ///
    /// This is the gamepad's Start button, and it exists because the alternative was the
    /// client keeping its own on/off belief — which drifts from the robot's the moment
    /// anything else moves the state (`robot.relax`, the shutdown sequence, either side
    /// restarting), and a stale belief turns Start into a button that does nothing every
    /// other press. The robot owns the toggle, so a press always means "the other one".
    ///
    /// Toggling OFF holds a seated robot in its current pose; other poses return to home.
    /// Toggling ON after a known seated stop settles the sitstand policy before rising.
    /// The reply's `reason` describes the requested state.
    #[serde(default)]
    pub toggle: bool,
}

// ── pad.* parameters ─────────────────────────────────────────────────────────

// ── results ──────────────────────────────────────────────────────────────────

#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct HelloResult {
    pub api_version: u32,
    pub daemon_version: Option<semver::Version>,
    /// Source revision of the **running** binary, or `None` for a build that did not come
    /// from CI (someone's laptop). Always serialised, including as `null`, so the wire
    /// shape does not depend on the value.
    pub revision: Option<String>,
}

/// Metadata preceding the binary tail of a local `media.frame` response.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct MediaFrameHeader {
    pub width: u32,
    pub height: u32,
    pub format: String,
    pub bytes: usize,
    pub captured_at_unix_us: u128,
    /// Degrees clockwise the camera is mounted from upright — the same number `media.video`
    /// tells a WebRTC peer, and zero when `--flip-in-pipeline` already turned these pixels.
    ///
    /// **Carried rather than written down.** The geometry above describes the bytes exactly as
    /// they are, and a consumer cannot recover the mount from them: a 180° mount is
    /// indistinguishable from an upright one, and a quarter turn is only a guess from the aspect
    /// ratio. A recorder building a dataset needs the angle programmatically, and a human
    /// converting a frame should not have to find a document to learn their picture is sideways.
    pub rotate: u32,
}
impl MediaFrameHeader {
    /// Bound allocation and reject malformed geometry before decoding pixels.
    pub fn valid_uyvy(&self) -> bool {
        self.width > 0
            && self.height > 0
            && self.width.is_multiple_of(2)
            && self.format == "UYVY"
            && matches!(self.rotate, 0 | 90 | 180 | 270)
            && self.bytes <= 16 * 1024 * 1024
            && (self.width as usize)
                .checked_mul(self.height as usize)
                .and_then(|n| n.checked_mul(2))
                == Some(self.bytes)
    }
}

/// Answer to [`Call::RobotSafeToRestart`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SafeToRestartResult {
    pub safe: bool,
    /// Why not, when `safe` is false. Displayable.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// Answer to [`Call::RobotHealth`].
///
/// A robot that is up but *not* healthy must say so rather than fail to answer: the
/// difference decides whether an update rolls back for a known reason or for a timeout.
// No `Eq`: the battery reading is a float. Nothing compares these for exact equality
// outside tests, where `PartialEq` is what `assert_eq!` needs anyway.
//
// `Default` is "nothing known": not healthy, nothing measured. That is the honest starting
// point — and it means the next reported field added here does not break every caller that
// builds one.
#[derive(Debug, Clone, PartialEq, Default, Serialize, Deserialize)]
pub struct HealthResult {
    pub healthy: bool,
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub wing_flap_enabled: bool,
    /// Inclusive raw position limits for HX action editing, indexed by servo ID.
    #[serde(default, skip_serializing_if = "std::collections::BTreeMap::is_empty")]
    pub action_position_limits: std::collections::BTreeMap<u8, [u16; 2]>,
    /// ID200 firmware version read by the bus owner, when available.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub imu_firmware_version: Option<String>,
    /// Set when the reason is a property of the *board*, not of the running release.
    ///
    /// The whole point of the health gate is to answer "did this release break the robot?".
    /// A robot with no servo power answers nothing about the release: it reported exactly
    /// the same before the swap, and reverting cannot change it — so rolling back only
    /// wastes an update and churns the boot counter. Such conditions are reported here so
    /// the gate can commit anyway, while a release that genuinely broke the control loop
    /// still reverts.
    ///
    /// Only meaningful when `healthy` is false. Defaults to false, so an older `robotd`
    /// that does not send it keeps the previous strict behaviour.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub degraded: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
    /// Motor-bus voltage, when it has been read.
    ///
    /// **Reported, never judged.** Nothing here may influence `healthy` or `degraded`: a flat
    /// pack is a fact about the robot, and a release rolled back over one would be replaced by
    /// a release judged on the same flat pack — so the robot could not be updated at all until
    /// someone charged it. It rides on this method because this is the one a human already
    /// asks (`robotctl health`), not because the gate has any use for it.
    ///
    /// Absent means *not known yet* — the first second after startup, a bus that cannot
    /// answer, or an older `robotd`. Absent is not zero volts, and a client must not render
    /// it as an empty battery.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub battery: Option<Battery>,
    /// Hottest servo, when temperatures have been read. Same rule as the battery: reported,
    /// never judged.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub motors: Option<MotorThermal>,
    /// Board temperature in °C — the hottest of the SoC's thermal zones.
    ///
    /// Distinct from [`Self::motors`], and the pair is the point: a robot that has been walking
    /// has hot *servos*, while a board in a warm enclosure with a blocked vent has a hot *SoC*
    /// and cool motors. They fail differently and are fixed differently, and one number cannot
    /// stand for both.
    ///
    /// Absent off Linux, and on a kernel without thermal sysfs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpu_temp_c: Option<f64>,
    /// What the board is allowed to clock at, and how far the thermal governor has wound it
    /// down. Reported, never judged — same rule as the battery above.
    ///
    /// Travels beside [`Self::cpu_temp_c`] because the temperature alone does not say what the
    /// heat is costing: a board sitting at 95 °C has already been cut to a fraction of its
    /// clock, and a duck walking badly at that point is short of CPU, not short of policy.
    ///
    /// Absent off Linux, and on a kernel with no `cpufreq` sysfs.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub cpu_throttle: Option<CpuThrottle>,
    /// The control loop's own numbers — the ones `healthy` was decided from.
    ///
    /// Carried so a verdict can be *checked* rather than taken on faith. "unhealthy: control
    /// loop at 43.9 Hz" is a better bug report when the reader can also see that the loop has
    /// ticked two million times and missed none of its deadlines, which says late wakeups
    /// rather than overrunning work.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub control_loop: Option<LoopHealth>,
    /// What the motor bus is doing. Present on every answer; the zero values are meaningful
    /// ("no failures"), not missing data.
    #[serde(default)]
    pub bus: BusHealth,
    /// Orientation source. Absent from an older `robotd`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub imu: Option<ImuHealth>,
}

/// The control loop's rate and timing.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LoopHealth {
    /// What the loop is configured to run at, so the achieved figure means something without
    /// the reader having the params file open.
    pub target_hz: f64,
    /// Achieved rate over the last window. `None` until the first window closes — which is
    /// *unknown*, not zero: a rate of 0 Hz describes a stopped loop, and printing that for
    /// the first second of every robot's uptime would be a lie.
    pub achieved_hz: Option<f64>,
    pub ticks: u64,
    /// Ticks whose work overran the period, cumulative. Distinct from a rate shortfall: this
    /// is the loop doing too much, a low rate is the loop being woken late, and telling them
    /// apart is the difference between optimising and fixing a timer.
    pub missed: u64,
    /// Age of the last completed tick. Large means wedged.
    pub last_tick_age_ms: u64,
}

/// The motor bus, as the loop sees it.
///
/// `#[serde(default)]` for the reason spelled out on [`ImuHealth`], and it applies here even more
/// plainly: these are failure counters whose zero the doc comments below already call meaningful.
/// An older `robotd` that omits one is saying "no failures", not "unknown".
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct BusHealth {
    /// Consecutive failed reads; any success resets it. One is ordinary on a serial bus,
    /// which is why the cumulative count is not what is reported.
    pub consecutive_errors: u32,
    /// Control-loop bus reads that exhausted the receive timeout, since robotd started.
    /// Absent when the producer does not report this counter.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub read_timeouts: Option<u64>,
    /// Failed attempts to bring the bus up at all. Non-zero means the loop has never
    /// commanded anything and is still waiting for a robot to answer — the signature of
    /// servo power being off.
    pub startup_failures: u32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct ImuHealth {
    /// Has the orientation filter converged?
    pub ready: bool,
    /// Reads that returned the previous sample unchanged, cumulative since startup.
    ///
    /// Sporadic hits are ordinary and say nothing about whether orientation is live *now*: the
    /// control loop and the board keep their own clocks, so a tick landing inside one board
    /// refresh legitimately sees the same bytes twice. Useful for scale — a handful over an
    /// hour is a healthy board — and misleading on its own, which is why it travels with the
    /// run below rather than being reported alone.
    pub stale_blocks: u64,
    /// Length of the current unbroken run of stale reads; any fresh block resets it to zero.
    ///
    /// This is the one worth alarming on. A board that has stopped fusing keeps answering the
    /// `sync_read` — so the bus reports no error and `ready` stays true — and repeats itself on
    /// every tick, which makes the run climb without bound. See [`ImuHealth::frozen`].
    pub consecutive_stale_blocks: u64,
}

impl ImuHealth {
    /// Run length at which orientation is called frozen rather than hiccuping.
    ///
    /// 25 reads is half a second at 50 Hz: long enough that no ordinary hiccup reaches it, short
    /// enough to be prompt, and the same span `SflpDecoder::ready` waits for before it will
    /// treat the chip's output as a measurement. `duck-control`'s journal warning uses the same
    /// number — deliberately, so the log and the report agree about what "frozen" means — but
    /// keeps its own copy, because the hardware layer does not depend on this IPC vocabulary.
    pub const FROZEN_RUN: u64 = 25;

    /// Is orientation frozen *now*, as opposed to having hiccuped at some point?
    ///
    /// The distinction is the whole reason both counters exist: reporting any non-zero total as
    /// a possible dead IMU meant a healthy robot wore an alarm for its entire uptime, and a
    /// warning that fires on a healthy robot is a warning nobody reads.
    pub fn frozen(&self) -> bool {
        self.consecutive_stale_blocks >= Self::FROZEN_RUN
    }
}

/// How hard the board is being clocked down, and what it is being clocked down to.
///
/// Two readings of one thing, because either alone is half an answer. The level is the thermal
/// governor's own action — it says *heat* is the cause — but it is an index into a frequency
/// table, so "6 of 6" tells nobody what the robot lost. The ceiling is what it lost, in the
/// units the board is specified in, but a low ceiling can also be a userspace policy rather
/// than heat. Together they say both, and disagreeing (`level: 0` under a lowered ceiling) is
/// itself the useful reading.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct CpuThrottle {
    /// The cpufreq cooling device's current state: 0 is unthrottled, `max_level` is as far down
    /// as the governor can go.
    pub level: u32,
    /// The deepest state that device has, so `level` means something without the reader
    /// knowing the board. Zero when no cpufreq cooling device was found — the ceiling below is
    /// then the whole answer.
    pub max_level: u32,
    /// What the CPU may currently clock to, in kHz — the kernel's `scaling_max_freq`, not the
    /// instantaneous frequency. The instantaneous one is mostly a statement about how busy the
    /// board is; this is a statement about what it is *allowed* to do.
    pub khz: u32,
    /// What it could clock to cold, in kHz — `cpuinfo_max_freq`.
    pub max_khz: u32,
}

impl CpuThrottle {
    /// Is anything holding the clock down?
    ///
    /// Either reading counts. The governor having wound the level up is the ordinary case, and
    /// a ceiling below the hardware maximum with the level still at zero is the other one —
    /// somebody pinned it from userspace, which is worth seeing rather than hiding because the
    /// thermal governor was not the one who did it.
    pub fn throttled(&self) -> bool {
        self.level > 0 || (self.max_khz > 0 && self.khz < self.max_khz)
    }
}

/// Servo case temperature, reduced to the part worth acting on.
///
/// The hottest joint rather than a mean over fifteen: a knee holding a squat runs far hotter
/// than the mouth, and averaging hides the one servo approaching the overheat shutdown its
/// error mask latches on.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MotorThermal {
    /// Name of the hottest joint, as [`JOINT_NAMES`] spells it.
    pub hottest: String,
    pub max_c: f64,
    pub mean_c: f64,
}

/// Motor-bus voltage, and what fraction of a pack that is.
///
/// Both, deliberately. Volts is the measurement; percent is a *mapping* over a pack the
/// robot knows and a client should not have to (`duck_control::model::battery_percent`).
/// The prototype shipped volts only, and the mapping was duplicated into the app — which is
/// how two screens end up disagreeing about the same battery.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Battery {
    pub volts: f64,
    pub percent: f64,
}

/// Answer to a discrete intent — [`Call::RobotStop`], [`Call::RobotEnable`].
///
/// `accepted: false` is a normal outcome, not an error: safety may refuse to enable a
/// policy on a fallen robot, and the caller needs to know *why* rather than receiving a
/// JSON-RPC error that reads as "something broke".
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct IntentResult {
    pub accepted: bool,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

impl IntentResult {
    pub fn accepted() -> Self {
        Self {
            accepted: true,
            reason: None,
        }
    }

    /// Accepted, and there was nothing to do — the robot is already in the state asked for.
    ///
    /// Distinct from [`Self::accepted`] only by carrying a reason, which is the whole signal: an
    /// acceptance that queued no work still succeeded, but a caller that then waits for something
    /// to change is waiting for a change that is never coming. `robot.loadPolicy` is the case
    /// this exists for — resetting a slot that was never overridden would otherwise send the
    /// robot home, reload every network and come back to exactly what it was running.
    pub fn already(reason: impl Into<String>) -> Self {
        Self {
            accepted: true,
            reason: Some(reason.into()),
        }
    }

    pub fn refused(reason: impl Into<String>) -> Self {
        Self {
            accepted: false,
            reason: Some(reason.into()),
        }
    }
}

/// What the robot is doing, pushed as [`method::ROBOT_STATE`].
///
/// **It reports what was refused, not just what happened.** Safety clamps things
/// constantly, and a client watching the robot ignore its command with no explanation
/// cannot tell a bug from a limit. That is why `applied` and `limited_by` exist beside
/// `requested` rather than the stream carrying only outcomes.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct RobotState {
    /// Seconds since the daemon started. Monotonic: it is for correlating samples, not for
    /// telling the time.
    pub t: f64,
    #[serde(rename = "move")]
    pub movement: MoveState,
    pub head: [f64; 4],
    /// Which policy drove this tick: `walk`, `stand`, or `held` when none did.
    pub policy: String,
    /// Coordinated tracking phase, or fall recovery during an autonomous task.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tracking_phase: Option<CoordinatedTrackingPhase>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pickup_stage: Option<PickupStage>,
    pub safety: SafetyState,
    #[serde(rename = "loop")]
    pub control_loop: LoopState,
    /// Measured joint angles, radians, indexed as [`JOINT_NAMES`].
    pub joints: Vec<f64>,
    /// What was commanded, so a viewer can show tracking error rather than guessing at it.
    pub targets: Vec<f64>,
    /// Measured joint velocities, rad/s, indexed as [`JOINT_NAMES`].
    ///
    /// Read in the same twelve-byte block as [`Self::joints`] — `present_pwm`,
    /// `present_current`, `present_velocity`, `present_position` are contiguous at register 124,
    /// so the control loop already has this every tick at no extra bus cost. It stopped at the
    /// wire only because nothing had asked for it.
    ///
    /// Differencing [`Self::joints`] between frames is not the same thing: a subscriber
    /// decimated to 10 Hz differences across five ticks, and any dropped frame silently
    /// becomes a velocity spike.
    ///
    /// `default` so a frame from a `robotd` predating this field still parses, on the same rule
    /// as [`Self::odom`]. Empty means *not reported*, which is not the same as a robot at rest —
    /// a client must not render it as zero velocity.
    ///
    /// Three things make it empty, and nothing on the wire tells them apart: a daemon older
    /// than v36; a backend with nothing to measure — `--fake` has no servos, and a simulator
    /// may send no load for [`Self::currents_ma`]; and `[control] publish_velocity_and_load =
    /// false` in `robotd.toml`, which is how an operator takes the bytes off the stream. All
    /// three say the same thing — this robot is not telling you — and none of them is a zero.
    /// (v36)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub velocities: Vec<f64>,
    /// Present current magnitude per joint, mA, indexed as [`JOINT_NAMES`].
    ///
    /// Magnitude, not a signed current: the sign is dropped in the bus driver
    /// (`duck_control::bus`, the `.abs()` on the present-current word), not in the control
    /// loop and not here. What a consumer wants is load, and load is what this is.
    ///
    /// **Direction is not recoverable from [`Self::velocities`].** That works while a joint is
    /// moving, and the cases this field exists for are the still ones: a joint holding a squat,
    /// a foot taking weight and a hand pressing on the beak are all near-zero velocity at
    /// non-zero current, where a push and a pull read alike. Wanting the direction of an
    /// external force is a reason to carry the sign, not something to derive downstream.
    ///
    /// This is the robot's only measure of external force. Those three, and a servo on its way
    /// to latching its overload shutdown, are visible here and nowhere else on this wire.
    ///
    /// Same `default` rule as [`Self::velocities`], and the same three ways of being empty:
    /// empty is *not reported*, never zero load. (v36)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub currents_ma: Vec<f64>,
    /// Per-servo measurements from the same motor-bus read, when supplied by the backend.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub servo_status: Vec<ServoStatus>,
    /// Where contact odometry believes the robot is. `default` so a frame from
    /// a `robotd` predating the estimator still parses — zeros, like a robot
    /// that has not moved.
    #[serde(default)]
    pub odom: OdomState,
    /// `CLOCK_MONOTONIC` at this tick, nanoseconds — the same clock as [`TofFrame::t_ns`], so a
    /// mapper can put a state sample and a depth frame on one axis. Zero from a daemon predating
    /// it; `t` is still the loop's own elapsed time. (v24)
    #[serde(default)]
    pub t_ns: u64,
    /// The trunk IMU as the loop read it this tick. Absent from a daemon predating it, or while
    /// no sensors have been read. (v24)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub imu: Option<ImuState>,
    /// Where the camera and the ToF sensor are in the trunk frame at this tick's measured head
    /// joints, from the same head FK `robot.look` uses. Published so a client that pairs a picture
    /// with a pose never carries its own copy of the kinematics. (v24)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub frames: Option<FramesState>,
    /// Every body's pose in the trunk frame this tick, in [`ModelResult::skeleton`] order, from the
    /// same head FK `robot.look` uses — the whole skeleton, so a viewer can draw the robot moving
    /// for real. `frames` is a few leaves of this. Empty from a daemon predating it. (v25)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skeleton: Vec<PoseState>,
}

#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
pub struct ServoStatus {
    pub raw: u16,
    pub load_percent: f64,
    pub voltage: f64,
    pub temperature: f64,
    pub packet_status: u8,
    pub register_status: u8,
    pub moving: bool,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CoordinatedTrackingPhase {
    InitialHead,
    Approach,
    FinalAlignment,
    Confirming,
    ReturningHead,
    Standing,
    WaitingAction,
    MouthBeforeAction,
    RunningAction,
    MouthAfterAction,
    HoldingStand,
    WaitingTarget,
    Searching,
    PausedVision,
    WaitingFeedback,
    WaitingRobot,
    Fallen,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PickupStage { Before, After }

/// The trunk IMU, in [`RobotState::imu`]. Trunk frame: x forward, y left, z up.
#[derive(Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ImuState {
    /// Angular velocity, rad/s.
    pub gyro: [f64; 3],
    /// Orientation trunk → world, scalar-first `[w, x, y, z]`. The world is the IMU's own
    /// gravity-aligned frame with an arbitrary yaw at boot — the same frame `odom` lives in.
    pub quat: [f64; 4],
}

/// A pose in the trunk frame: position in metres, orientation scalar-first `[w, x, y, z]`.
#[derive(Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct PoseState {
    pub pos: [f64; 3],
    pub quat: [f64; 4],
}

/// Sensor poses in the trunk frame, in [`RobotState::frames`].
///
/// Conventions, stated once: `camera` is the OpenCV camera frame (+x right, +y down, +z along
/// the optical axis) — the frame intrinsics and a pixel's ray are expressed in. `tof` is the
/// VL53L5CX/L8CX integration frame (+x along the optical axis, +y left, +z up), the frame
/// [`ModelResult::tof_beams`] is stated in. Both come from `kinematics::head::HeadFk`.
#[derive(Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct FramesState {
    pub camera: PoseState,
    pub tof: PoseState,
    /// The head IMU (BMI088) in the trunk frame. The `head_imu.stream` samples are in the IMU's
    /// own tilted axes; this pose (sensor→trunk, from the same head FK) is how a consumer rotates
    /// them into the trunk/camera frame. Absent from a daemon predating it. (v24)
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub head_imu: Option<PoseState>,
}

/// Answer to [`Call::RobotModel`]: the geometry that does not change while the robot runs.
///
/// Everything a mapper needs beyond the per-tick poses in [`RobotState::frames`], so that the
/// kinematics stay in one place — the `kinematics` crate — and a laptop or a server asks rather
/// than transcribes. Angles and distances in radians and metres.
#[derive(Debug, Default, Clone, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct ModelResult {
    /// Which MJCF asset the numbers come from, e.g. `alpha`.
    pub asset: String,
    /// Height of the trunk origin above the floor when standing at rest.
    pub trunk_height_m: f64,
    /// Every joint, in [`RobotState::joints`] order.
    pub joint_names: Vec<String>,
    /// The four head joints in the order [`RobotState::head`] uses.
    pub head_joints: Vec<String>,
    /// Unit direction of each ToF zone in the sensor frame, row-major like
    /// [`TofFrame::distance_mm`]: row 0 is the top of the grid, column 0 the sensor's left.
    pub tof_beams: Vec<[f64; 3]>,
    /// The sensor's field of view per axis, degrees.
    pub tof_fov_deg: f64,
    /// Sensor poses at every head joint zero — a fixed reference; the live ones are in
    /// [`RobotState::frames`].
    pub frames_at_zero: FramesState,
    /// The body tree the per-tick [`RobotState::skeleton`] poses are stated in: each link's name
    /// and parent, in the same order. Empty from a daemon predating it. (v25)
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub skeleton: Vec<SkeletonLink>,
}

/// One link in the body tree — a name and its parent — so a viewer can match a
/// [`RobotState::skeleton`] pose to a link and draw the edge to its parent. (v25)
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct SkeletonLink {
    /// The MJCF body name, e.g. `trunk_base`, `upper_leg_left`.
    pub name: String,
    /// Index of this link's parent in [`ModelResult::skeleton`], or `None` for the root.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub parent: Option<usize>,
}

/// The contact-odometry estimate: trunk pose in the world frame the IMU chose
/// at boot. There is no magnetometer and no absolute reference — this frame is
/// "wherever the robot was when it came up", which is exactly what relative
/// motion (walked distance, turn angle, a ToF map) needs and all it promises.
#[derive(Debug, Default, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct OdomState {
    /// Trunk position, metres. Z is height above the ground plane.
    pub position: [f64; 3],
    /// Heading, radians.
    pub yaw: f64,
}

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct MoveState {
    pub requested: [f64; 3],
    pub applied: [f64; 3],
    /// Empty when the command went through untouched.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub limited_by: Vec<String>,
}

// `Eq` is gone with the arrival of a float: gravity is a measurement, and exact equality on
// one is not a comparison anybody should be offered.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SafetyState {
    pub fallen: bool,
    /// Gains have been dropped so the robot yields.
    pub limp: bool,
    /// Projected gravity in the trunk frame, the input `fallen` is decided from. Upright is
    /// about `[0, 0, -1]`.
    ///
    /// Reported because the verdict alone is not diagnosable: "the robot is down" and "the
    /// IMU is mounted differently than this build assumes" produce an identical `fallen`, and
    /// telling them apart otherwise means stopping the daemon and reaching for another tool.
    #[serde(default)]
    pub gravity: [f64; 3],
    /// Position P gain last written to the servos, or `None` before the first write.
    ///
    /// What the robot is actually running at, not what was asked for: safety overrides the
    /// requested gain when it decides the robot has fallen, and that override was invisible.
    #[serde(default)]
    pub gain: Option<u16>,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct LoopState {
    /// Achieved rate over the last window. Zero until the first window closes.
    pub hz: f64,
    /// Ticks whose work overran the period, cumulative.
    pub missed: u64,
}

/// Answer to [`Call::RobotModelApi`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ModelApiResult {
    /// Sensor-input / actuator-output contract this build implements.
    ///
    pub model_api: u32,
}



// ── pad.* results ────────────────────────────────────────────────────────────

/// One entry in the skill table, as a client sees it and as it is written back.
///
/// **The same shape read and written**, so a client can list, change one field and send it back
/// without knowing which fields it is allowed to omit. Every optional one means "the default for
/// this", which is what an absent key in `[[policy.skill]]` means too.
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields, default)]
pub struct SkillParams {
    /// What `robot.do` answers to. The key of the table: setting an existing name replaces it.
    pub name: String,
    /// The `.onnx`. Absent means the file this robot's own set ships under `<name>.onnx`, which
    /// is what makes overriding a built-in's *timing* possible without naming its file.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub path: Option<String>,
    /// Seconds it runs. Required for a skill this robot does not already have — a policy that
    /// holds until told otherwise has no length of its own and something must choose one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub duration: Option<f64>,
    /// The twist fed to the network while it runs. Absent is all zeros, which is what a policy
    /// trained on `zero_command_padding` expects and what most one-shots want.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub command: Option<[f64; 3]>,
    /// The twist driven on the way back, for a policy that does not end itself. A manifest's
    /// `command.idle` is where this comes from when there is one.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unwind: Option<[f64; 3]>,
    /// Seconds spent driving `unwind` before handing back to the gait.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unwind_s: Option<f64>,
    /// Whether a request arriving while it runs starts another when this one finishes.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub chain: Option<bool>,
    /// Scales raw output into a joint offset, when this skill wants its own.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub action_scale: Option<f64>,
    /// Servo gain relative to the gait's, when this skill wants its own.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub gain_ratio: Option<f64>,
    /// Read-only: whether config has an opinion about this skill, or it is one the release ships.
    /// Ignored on the way in — a client cannot make a built-in an override by saying so.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub overridden: bool,
}

/// Parameters for [`Call::RobotRemoveSkill`].
#[derive(Debug, Clone, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SkillNameParams {
    pub name: String,
}

/// Answer to [`Call::RobotSkills`].
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct SkillsResult {
    /// Every skill this robot has, in the order `robot.do` tries them.
    pub skills: Vec<SkillParams>,
    /// Names `robot.do` answers to that are **not** in the table above, because the daemon drives
    /// them itself — `ground_pick` writes a scripted phase, `sit_toggle` is latched. A client
    /// listing what a robot can do needs both, and neither can be edited here.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub built_in: Vec<String>,
}

/// Parameters for [`Call::PadBind`].
#[derive(Debug, Clone, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct PadBindParams {
    /// `"a"`, `"b"`, `"x"`, `"y"`, `"lb"` or `"rb"`. A string for the reason a slot is one: a
    /// button this build does not have should be refused with the list of ones it does.
    pub button: String,
    /// Three states in one field, the same shape [`LoadPolicyParams`] uses for a path.
    ///
    /// - a name — run that skill;
    /// - `""` — the button does nothing, switched off on purpose;
    /// - absent — put it back to what this robot ships with.
    ///
    /// "Off" and "back to the default" are genuinely different wishes and a client needs both, so
    /// neither can be spelled the way the other is.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub skill: Option<String>,
}

/// Answer to [`Call::PadBindings`].
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct PadBindingsResult {
    /// One entry per bindable button, in the order a listing should show them.
    pub bindings: Vec<PadBinding>,
}

/// What one pad button runs.
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct PadBinding {
    pub button: String,
    /// Empty means switched off, which is not the same as a button this robot cannot bind — those
    /// are simply absent from the list.
    pub skill: String,
    /// Whether this differs from what the robot ships with, so a client can show what somebody
    /// changed without knowing the defaults itself.
    pub overridden: bool,
    /// Set when the bound name is not a skill this robot has: a button that will do nothing when
    /// pressed. Nothing else reports this, and pressing it is otherwise the only way to find out.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

// ── pad input, as the kernel delivers it ─────────────────────────────────────

/// How the cadence of raw pad reports is judged.
///
/// Shared so the live view in `robotctl monitor` and `scripts/pad-link-test.sh` reach the same
/// verdict about the same link: two tools that disagree about what counts as a stall are two tools
/// nobody can compare. The script keeps its own copies of these numbers deliberately — it is a
/// `/bin/sh` file that has to run on a board with none of this compiled — and names them there.
pub mod pad_link {
    /// Under this, a late report is invisible to whoever is driving. Over it, the robot feels
    /// sticky.
    pub const NOTABLE_MS: u64 = 100;

    /// Where `robotd` zeroes the velocity: the default of its `safety.deadman_ms`. A gap past this
    /// is not a latency complaint, it is the robot stopping.
    pub const DEADMAN_MS: u64 = 500;

    /// Past this, silence is the operator rather than the radio.
    ///
    /// An evdev device sends nothing while nothing moves, so a pad at rest is indistinguishable
    /// from a link that has stopped delivering — except by duration. A link silent this long would
    /// have hit its supervision timeout and dropped, and a drop is visible on its own. Counting
    /// quiet as a stall is how the first real measurement of this robot reported a 75-second
    /// breach of the deadman on a link that never faltered.
    pub const IDLE_MS: u64 = 5000;
}

/// The pad's input device, as the kernel describes it.
///
/// Sent when a subscriber attaches and again whenever the device changes, because every number in
/// a [`PadFrame`] is meaningless without it: `ABS_X = 1583` is a stick position only once you know
/// the axis runs −32768..32767 on this pad and 0..65535 on the next one.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadInputDevice {
    /// As the pad calls itself: "Xbox Wireless Controller".
    pub name: String,
    /// The event node being read, `/dev/input/event5`.
    ///
    /// Worth reporting because it *changes*: a pad that drops and comes back is often a different
    /// number, and one stale path in a log is how two sessions get read as one.
    pub node: String,
    /// The pad's address, as the kernel has it. This is what ties a report stream to a `btmon`
    /// capture of the same link.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub unique: Option<String>,
    /// `0x0005` for Bluetooth, `0x0003` for USB — [`Self::over_bluetooth`].
    pub bus: u16,
    pub vendor: u16,
    pub product: u16,
    /// Every absolute axis the device declares, with the range its values live in.
    pub axes: Vec<PadAxis>,
    /// Every button it declares. The whole list, not the ones this build has a use for: a pad
    /// whose Start does nothing is a pad someone needs to see the raw code of.
    pub buttons: Vec<PadKey>,
}

impl PadInputDevice {
    /// Bus id of a Bluetooth device, from `linux/input.h`.
    pub const BUS_BLUETOOTH: u16 = 0x0005;
    /// Bus id of a USB device.
    pub const BUS_USB: u16 = 0x0003;

    /// Is this pad on the radio at all?
    ///
    /// A pad on a cable has no link to measure, and saying so beats reporting a flawless one —
    /// `pad-link-test.sh` refuses to run in that case for the same reason.
    pub fn over_bluetooth(&self) -> bool {
        self.bus == Self::BUS_BLUETOOTH
    }
}

/// One absolute axis, with the range and the noise floor the driver claims for it.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadAxis {
    /// The evdev code: `ABS_X` is 0.
    pub code: u16,
    /// `ABS_X`, as `linux/input-event-codes.h` spells it.
    pub name: String,
    pub min: i32,
    pub max: i32,
    /// The driver's own dead zone for this axis, in axis units.
    ///
    /// A *hardware* claim about where centre stops being centre, and worth having next to the
    /// live value: a stick whose rest position sits outside it is a stick that will creep,
    /// whatever `padd`'s own `--deadzone` then does about it.
    pub flat: i32,
    /// Changes smaller than this the driver considers noise.
    pub fuzz: i32,
    /// Where the axis was when the device was described, so a subscriber starts with the whole
    /// picture rather than with whatever moves first.
    pub value: i32,
}

/// One button, and whether it was held when the device was described.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadKey {
    /// The evdev code: `BTN_SOUTH` is 0x130.
    pub code: u16,
    pub name: String,
    pub pressed: bool,
}

/// What arrives on a [`method::PAD_INPUT`] subscription.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "report", rename_all = "snake_case")]
pub enum PadReport {
    /// A pad's event node is open and reports are coming. Sent on subscribing if a pad is already
    /// connected, and again each time one appears, so a subscriber has one code path for "already
    /// there" and "turned up later".
    Attached { device: Box<PadInputDevice> },
    /// One report, as the kernel framed it.
    Frame(PadFrame),
    /// The node closed: the pad dropped, was switched off, or `padd` stopped reading it.
    Detached {
        /// Why, in `padd`'s words. Not a code — nothing acts on this, and the honest answer is
        /// usually an errno the operator wants verbatim.
        why: String,
    },
    /// The pad has an inertial unit and its node is open. Sent on subscribing if one is already
    /// being read, and again each time one appears — the same one code path as `Attached`.
    ///
    /// Independent of `Attached`: the IMU is a second evdev device with a life of its own, and a
    /// pad without one simply never sends this. Everything in a [`PadImuSample`] is read against
    /// the device here.
    ImuAttached { device: Box<PadImuDevice> },
    /// Inertial samples, as many as the kernel handed over in one read — see [`PadImuBatch`].
    Imu(PadImuBatch),
    /// The IMU node closed.
    ImuDetached { why: String },
}

/// A pad's inertial unit, as the kernel describes it.
///
/// One device rather than six axes in [`PadInputDevice::axes`], because the kernel keeps them
/// apart: an accelerometer node carries `INPUT_PROP_ACCELEROMETER` and its `ABS_X..Z` are metres
/// per second squared, not a stick. Reading them as a stick is what gilrs would do, which is why
/// `padd` drives from the other node and this one is only ever tapped.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadImuDevice {
    /// As the kernel names it: "Nintendo Switch Pro Controller IMU".
    pub name: String,
    /// The event node being read.
    pub node: String,
    /// Raw units per **g** on the accelerometer axes, from the driver's `resolution`. 4096 on
    /// `hid-nintendo`. Zero when the driver did not say, in which case the raw numbers are all a
    /// reader has.
    pub accel_per_g: i32,
    /// Raw units per **degree per second** on the gyro axes. 14247 on `hid-nintendo`.
    pub gyro_per_dps: i32,
    /// The accelerometer's full scale, raw units, so a reader can tell a clipped sample.
    pub accel_max: i32,
    /// The gyro's full scale, raw units.
    pub gyro_max: i32,
}

/// The inertial samples one read of the IMU node produced.
///
/// Samples are batched per kernel read to reduce per-message overhead. The viewer processes them
/// in order, with every sample preserved.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadImuBatch {
    /// In the order the kernel delivered them, oldest first. Never empty on the wire.
    pub samples: Vec<PadImuSample>,
    /// Batches this subscriber missed because its own socket was behind, since the last one it did
    /// receive. Counted apart from [`PadFrame::socket_dropped`]: a dropped IMU batch says nothing
    /// about the stick reports.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub socket_dropped: u64,
}

/// One inertial sample: everything the IMU node delivered between two `SYN_REPORT`s.
///
/// Raw kernel units, deliberately — the tap hands out what the device said and the resolution to
/// read it with, and the conversion happens once, in the viewer. Six integers rather than a
/// `PadFrame`'s event list because this arrives at several hundred a second and every byte is
/// paid for on the board's CPU.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadImuSample {
    /// Samples since this IMU attached, counted by `padd`. A hole is a batch this subscriber
    /// missed — [`PadImuBatch::socket_dropped`].
    pub seq: u64,
    /// The kernel's timestamp, microseconds since the epoch — the same clock and the same
    /// caveats as [`PadFrame::at_us`].
    pub at_us: u64,
    /// `ABS_X`, `ABS_Y`, `ABS_Z`: acceleration, including gravity. At rest on a table the axis
    /// pointing up reads about `+accel_per_g`.
    pub accel: [i32; 3],
    /// `ABS_RX`, `ABS_RY`, `ABS_RZ`: angular rate about the same three axes.
    pub gyro: [i32; 3],
}

/// One report from the pad: everything the kernel delivered between two `SYN_REPORT`s.
///
/// **The report, not the event, is the unit of a radio's cadence.** One flick of a stick is four
/// events in a single report, and counting events instead turns one late report into four.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadFrame {
    /// Reports since this device attached, counted by `padd`.
    ///
    /// A hole in it means the *socket* fell behind — see [`Self::socket_dropped`]. A report the
    /// pad never sent leaves no hole at all, which is the whole difficulty of measuring this:
    /// absence is not an event, and only the clock can find it.
    pub seq: u64,
    /// The kernel's timestamp on the report, microseconds since the epoch.
    ///
    /// **Not the time `padd` read it.** `input_event.time` is stamped as the kernel takes the
    /// report off the transport, so a cadence measured from it is the pad's own and survives
    /// `padd` being scheduled late. It is also what lines this stream up against a `btmon`
    /// capture of the same seconds.
    pub at_us: u64,
    /// Microseconds since the previous report. Absent for the first one after attaching, where
    /// there is nothing to measure from.
    ///
    /// **Signed, because it can genuinely be negative.** `input_event.time` is `CLOCK_REALTIME`,
    /// which is the price of [`Self::at_us`] lining up with a `btmon` capture: a board with no RTC
    /// gets its clock stepped once its first NTP reply lands, and that step falls between two
    /// reports of a link that never faltered. A negative gap is that step, and reading it as a
    /// 40-year stall — or clamping it to zero and calling it the fastest report ever seen — are
    /// both worse than saying so.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub since_us: Option<i64>,
    /// Every event in the report, in the order the kernel delivered them.
    pub events: Vec<PadEvent>,
    /// `SYN_DROPPED` preceded this report: the kernel discarded events because **this reader**
    /// fell behind.
    ///
    /// It says nothing about the radio, and it makes [`Self::since_us`] here meaningless — the
    /// events that would have filled the gap were thrown away before anyone saw them.
    #[serde(default, skip_serializing_if = "not")]
    pub after_drop: bool,
    /// Reports this subscriber missed because its own socket was behind, since the last frame it
    /// did receive.
    ///
    /// A slow client and a stalled radio produce the same silence, and a debug view that cannot
    /// tell them apart is one that invents faults. `padd` never blocks its reader on a subscriber:
    /// it drops, counts, and says so here.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub socket_dropped: u64,
}

/// One evdev event, as it came off the device.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadEvent {
    /// The evdev type, numerically: `EV_SYN` 0, `EV_KEY` 1, `EV_ABS` 3.
    pub kind: u16,
    pub code: u16,
    pub value: i32,
    /// `ABS_X`, `BTN_SOUTH`, `SYN_REPORT` — the name `linux/input-event-codes.h` gives this
    /// type/code pair, so a captured line reads without a lookup table beside it. Numeric for a
    /// code the kernel headers this was built against do not name.
    pub name: String,
}

impl PadEvent {
    /// `EV_SYN` — bookkeeping: the report boundary, and the dropped marker.
    pub const SYNCHRONIZATION: u16 = 0x00;
    /// `EV_KEY` — a button changed state.
    pub const KEY: u16 = 0x01;
    /// `EV_ABS` — an absolute axis moved.
    pub const ABSOLUTE: u16 = 0x03;

    /// Did an axis move? The value is then a position in that axis's own range — see
    /// [`PadAxis::min`] and [`PadAxis::max`], which is why it cannot be read without them.
    pub fn is_axis(&self) -> bool {
        self.kind == Self::ABSOLUTE
    }

    /// Did a button change? `value` is 0 for released and non-zero for held: 1 on a press and 2 on
    /// an autorepeat, which a pad does not send but a reader must not mistake for a release.
    pub fn is_button(&self) -> bool {
        self.kind == Self::KEY
    }
}

/// Answer to [`Call::PadInput`].
///
/// `accepted` is not "a pad is connected". A subscription with no pad is normal and is half the
/// point: `padd` runs from boot waiting for one, and watching for it to appear is exactly what
/// this stream is for. The pad, when there is one, arrives as [`PadReport::Attached`].
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct PadInputResult {
    pub accepted: bool,
    /// Why not, when it was refused — a platform with no evdev to read.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

/// Answer to [`Call::TofStream`].
///
/// Describes the sensor rather than merely accepting, for the same reason
/// [`SubscribeResult`] names the policy: "subscribed" and "there is a sensor" are
/// different facts, and a viewer that cannot tell them apart shows an empty grid
/// for both a robot with no ToF fitted and one whose frames have not arrived yet.
///
/// Accepted with `sensor: None` is the ordinary state of a duck without the
/// sensor: `tofd` runs, the socket answers, and `unavailable` says why there is
/// nothing to show. The daemon keeps retrying, so a sensor fitted later needs no
/// reconnect — a fresh subscription will name it.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct TofStreamResult {
    pub accepted: bool,
    /// The sensor generation that answered, e.g. `VL53L8CX`. `None` when there is
    /// none — see `unavailable`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sensor: Option<String>,
    /// Why there is no sensor: not fitted, wrong generation, bus unreadable.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unavailable: Option<String>,
    /// Frame geometry, so a viewer can lay out before the first frame lands.
    pub rows: u8,
    pub cols: u8,
    /// Ranging rate the sensor was started at, Hz.
    pub hz: u8,
}

/// One 8×8 depth frame — a [`method::TOF_FRAME`] notification.
///
/// **Millimetres and ST's raw status, not metres.** JSON has no NaN, so a
/// distance-only frame would have to encode "no measurement" as a magic number;
/// carrying the status byte instead keeps the sensor's own three-way answer
/// intact — a range, nothing in range, or a measurement that failed. The `tof`
/// crate's `Frame::zone` is the interpretation, and consumers should use it
/// rather than re-deriving the thresholds.
///
/// `distance_mm` and `status` are parallel and row-major, `rows × cols` long.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct TofFrame {
    /// Frames since this `tofd` started, so a consumer can see a gap it did not
    /// cause. Not a wall clock: `tofd` has no business publishing one.
    pub seq: u64,
    /// Microseconds since `tofd` started — the sender's monotonic clock, like
    /// [`PadFrame::at_us`].
    pub at_us: u64,
    /// `CLOCK_MONOTONIC` when the frame was read, nanoseconds — the clock
    /// [`RobotState::t_ns`] shares. Zero from a `tofd` predating it. (v24)
    #[serde(default)]
    pub t_ns: u64,
    pub rows: u8,
    pub cols: u8,
    pub distance_mm: Vec<i16>,
    pub status: Vec<u8>,
}

/// Answer to [`Call::HeadImuStream`]. Describes the head IMU rather than merely accepting, like
/// [`TofStreamResult`]: a duck without the sensor still gets `accepted` with `sensor: None`.
#[derive(Debug, Clone, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct HeadImuStreamResult {
    pub accepted: bool,
    /// The IMU that answered, e.g. `BMI088`. `None` when there is none — see `unavailable`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub sensor: Option<String>,
    /// Why there is no IMU: not fitted, bus unreadable, chip-id mismatch.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub unavailable: Option<String>,
    /// Sample rate the reader runs at, Hz.
    pub hz: u8,
}

/// One head-IMU sample — a [`method::HEAD_IMU_FRAME`] notification.
///
/// The BMI088 on the HAT, read by `tofd` (it owns that I²C bus). All values are in the IMU's own
/// axes, which are tilted relative to the head/camera — the mount is not axis-aligned. To place a
/// sample in the trunk/camera frame, rotate it by [`FramesState::head_imu`] (the sensor→trunk
/// pose the kinematics compute for this tick). This is the head IMU, distinct from the body IMU
/// that [`RobotState::imu`] carries on the motor bus. Units: rad/s, m/s², unitless quaternion.
#[derive(Debug, Clone, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct HeadImuFrame {
    /// Samples since this `tofd` started — a consumer can see a gap it did not cause.
    pub seq: u64,
    /// Microseconds since `tofd` started (sender's monotonic clock, like [`TofFrame::at_us`]).
    pub at_us: u64,
    /// `CLOCK_MONOTONIC` when the sample was read, ns — the clock [`RobotState::t_ns`] shares.
    pub t_ns: u64,
    /// Angular velocity, rad/s, in the BMI088's own (tilted) sensor axes — NOT the head or
    /// camera frame. Combine with [`FramesState::head_imu`] (the sensor→trunk pose from the
    /// kinematics) to place it. See that field.
    pub gyro: [f32; 3],
    /// Specific force, m/s², BMI088 sensor axes.
    pub accel: [f32; 3],
    /// Madgwick orientation, scalar-first `[w, x, y, z]`, sensor→world (gravity down, yaw
    /// arbitrary). The world here is the IMU's own; relate it to the trunk via the mount pose.
    pub quat: [f32; 4],
    /// Chip temperature, °C.
    pub temp_c: f32,
}

/// `skip_serializing_if` for a `bool` that is false by default.
fn not(b: &bool) -> bool {
    !*b
}

/// `skip_serializing_if` for a counter that is zero on every healthy frame.
fn is_zero(n: &u64) -> bool {
    *n == 0
}

/// Re-exported so consumers spell version types with the *same* `semver` this crate
/// compiled against. Without it, a crate depending on `semver` separately can end up with
/// two incompatible copies of `Version` and a type error that reads as nonsense.
pub use semver;

// ── build identity ───────────────────────────────────────────────────────────

/// What a binary reports about itself: version, source revision, build time.
///
/// Lives here so every service answers "what was running when this happened?" the same
/// way. A version number alone does not answer it — two builds of `0.2.0` from different
/// commits are otherwise indistinguishable.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct BuildInfo {
    /// Crate version. All workspace crates share one version line because they ship in one
    /// artifact.
    pub version: &'static str,
    /// Git SHA, or `None` for a build that did not come from CI.
    ///
    /// Read from `DUCK_REVISION` **at compile time**: a shipped robot has no git
    /// repository. CI sets it; a laptop build honestly reports that it does not know.
    pub revision: Option<&'static str>,
    /// RFC 3339 build timestamp from `DUCK_BUILD_TIME`, or `None` locally.
    pub built_at: Option<&'static str>,
}

impl std::fmt::Display for BuildInfo {
    /// One line, greppable, and explicit about what is unknown — a support log that simply
    /// lacks a revision is ambiguous between "local build" and "we forgot to log it".
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{}", self.version)?;
        match self.revision {
            Some(rev) => write!(f, " (rev {rev}")?,
            None => write!(f, " (rev unknown, not a CI build")?,
        }
        match self.built_at {
            Some(at) => write!(f, ", built {at})"),
            None => write!(f, ")"),
        }
    }
}

/// Build identity of the **calling crate**.
///
/// A macro rather than a function because `env!` must expand in the caller: called from a
/// function here it would report this crate's version for everyone.
#[macro_export]
macro_rules! build_info {
    () => {
        $crate::BuildInfo {
            version: env!("CARGO_PKG_VERSION"),
            revision: option_env!("DUCK_REVISION"),
            built_at: option_env!("DUCK_BUILD_TIME"),
        }
    };
}

pub fn release_from_path(path: &str) -> Option<semver::Version> {
    let path = path.strip_suffix(" (deleted)").unwrap_or(path);
    let mut parts = path.split('/');
    while let Some(part) = parts.next() {
        if part == "releases"
            && let Some(version) = parts.next()
            && let Ok(version) = semver::Version::parse(version)
        {
            return Some(version);
        }
    }
    None
}

/// What a daemon says it is, published by the process itself at startup.
///
/// **Self-published, which is the whole design.** The alternative was reading `/proc/<pid>/exe` from
/// outside, and that was chosen for a bad reason: that an *old* daemon could not have learned to
/// publish anything. Designing around that bought a worse answer. A path names a release directory;
/// a process knows its own version, its own git revision and its own exe — and it can read
/// `/proc/self/exe` with no privilege at all, where reading another user's needs root.
///
/// So the two builds of `0.4.0` a dev channel produces are told apart here by `revision`, the field
/// that actually differs, rather than inferred from a directory name that happens to embed it. A
/// daemon too old to publish has no file and reports as `unknown`, which is honest — an inferred
/// release reads as authoritative.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Identity {
    pub service: String,
    /// Crate version, compiled in. Shared across the workspace, so not enough on its own.
    pub version: String,
    /// Git SHA, compiled in from `DUCK_REVISION`. `None` for a build that did not come from CI.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub revision: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub built_at: Option<String>,
    /// The resolved path this process was launched from, via `/proc/self/exe` — so it names the
    /// release directory even though the unit points at the `current` symlink.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub exe: Option<String>,
    pub pid: u32,
}

impl Identity {
    /// The release this process was installed as, when its path names one.
    pub fn release(&self) -> Option<semver::Version> {
        release_from_path(self.exe.as_deref()?)
    }
}

/// Write this process's identity where anything can read it.
///
/// Never fatal and never allowed to stop a daemon starting: a robot that would not come up because
/// it could not describe itself is a worse failure than one that cannot say what it is. The
/// directory is created if missing so a hand-run binary on a dev board still publishes; on the board
/// it is already there, made by `RuntimeDirectory=`.
pub fn publish_identity(service: &str, build: BuildInfo) -> Result<(), String> {
    let identity = Identity {
        service: service.to_owned(),
        version: build.version.to_owned(),
        revision: build.revision.map(str::to_owned),
        built_at: build.built_at.map(str::to_owned),
        exe: std::env::current_exe()
            .ok()
            .map(|path| path.display().to_string()),
        pid: std::process::id(),
    };

    let path = identity_path(service);
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let mut json = serde_json::to_vec(&identity).map_err(|e| e.to_string())?;
    json.push(b'\n');
    std::fs::write(&path, json).map_err(|e| format!("{}: {e}", path.display()))
}

/// What `mediad`'s capture path is doing, published for `robotctl` to read.
///
/// A file rather than a query, for the same reason [`Identity`] is one: it needs no socket, no
/// privilege and no protocol version, and it answers just as well when the daemon has stopped
/// (systemd removes the runtime directory with the unit, so absence means "not running").
///
/// `mediad` is not a request/response service — it routes calls upstream rather than answering
/// them — so adding a served call for this would mean giving it a socket it otherwise has no use
/// for. If a WebRTC peer ever needs these numbers, that is the moment to reconsider.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CameraStats {
    /// Measured delivery rate at the pad before the tee, frames per second.
    ///
    /// Measured *there* on purpose: every other place in that pipeline sits behind something that
    /// drops — a leaky queue, the encoder's queue, a `videorate drop-only` — and reporting one of
    /// those as the capture rate is a mistake this project has already made four times.
    pub fps: f64,
    /// What was asked for, so a reader can judge `fps` without knowing the configuration.
    pub target_fps: u32,
    pub width: u32,
    pub height: u32,
    /// GStreamer format name of what the capture path emits, e.g. `UYVY`.
    pub format: String,
    /// Frames delivered since start.
    pub frames: u64,
    /// Frames the *driver* captured and we never saw, counted from gaps in the sequence number
    /// `v4l2src` leaves in each buffer's offset. Distinct from frames dropped downstream by our
    /// own queues, which is a choice rather than a fault.
    pub dropped: u64,
    /// WebRTC peers currently being encoded for. Zero is normal — nothing encodes until someone
    /// connects.
    pub consumers: u32,
}

/// Where `mediad` publishes [`CameraStats`].
fn camera_stats_path() -> std::path::PathBuf {
    std::path::PathBuf::from("/run/mediad/camera.json")
}

/// Publish [`CameraStats`]. Never fatal: a robot that cannot describe its camera still has one.
pub fn publish_camera_stats(stats: &CameraStats) -> Result<(), String> {
    let path = camera_stats_path();
    if let Some(parent) = path.parent() {
        let _ = std::fs::create_dir_all(parent);
    }
    let mut json = serde_json::to_vec(stats).map_err(|e| e.to_string())?;
    json.push(b'\n');
    std::fs::write(&path, json).map_err(|e| format!("{}: {e}", path.display()))
}

/// What `mediad` published about its camera, or `None` — not running, no camera, or too old.
pub fn read_camera_stats() -> Option<CameraStats> {
    serde_json::from_slice(&std::fs::read(camera_stats_path()).ok()?).ok()
}

/// What one daemon published, or `None` if it published nothing.
///
/// `None` covers both "not running" — systemd removes the directory with the unit — and "too old to
/// publish". Those are told apart by the unit's state, a separate question with a separate answer.
pub fn read_identity(service: &str) -> Option<Identity> {
    let json = std::fs::read(identity_path(service)).ok()?;
    serde_json::from_slice(&json).ok()
}

/// The first line a daemon writes: its own identity.
///
/// At `warn` so it survives `RUST_LOG=warn` on a long-running board —
/// identifying the running build is not a debug-level concern. `exe` earns its place by naming the
/// release directory the process was actually launched from, which is the difference between "the
/// update worked" and "the symlink moved but systemd is still running the old path".
///
/// **Here rather than copied into each daemon, which is where it started.** Four of the five had an
/// identical private copy and `padd` had none, so `padd` was the one daemon whose journal could not
/// answer which build was running — discovered while chasing exactly that question. A shared
/// definition makes the next daemon's omission a missing call rather than a missing idea.
///
/// A macro, not a function, because [`build_info!`] reads `CARGO_PKG_VERSION` and `DUCK_REVISION`
/// through `env!` at the *call site*: a function here would report this crate's version for
/// everyone. It also keeps `tracing` out of this crate's dependencies, which are deliberately serde
/// and semver and nothing else — the expansion happens where `tracing` already is.
#[macro_export]
macro_rules! log_startup_identity {
    ($service:expr) => {{
        if let Err(e) = $crate::publish_identity($service, $crate::build_info!()) {
            // A warning: `robotctl health` will say `unknown` for this daemon, which is a worse
            // report rather than a broken robot.
            tracing::warn!(error = %e, "could not publish this process's identity");
        }
        tracing::warn!(
            service = $service,
            build = %$crate::build_info!(),
            exe = %std::env::current_exe()
                .map(|path| path.display().to_string())
                .unwrap_or_else(|_| "unknown".to_owned()),
            pid = std::process::id(),
            "starting"
        )
    }};
}

/// The clocks every daemon stamps with, so no two of them disagree about which clock
/// "monotonic" means. Nanoseconds. `monotonic` is `CLOCK_MONOTONIC` — what
/// [`RobotState::t_ns`] and [`TofFrame::t_ns`] carry; `realtime` is `CLOCK_REALTIME`, the
/// clock RTCP sender reports are stated in, read together in `media.video` so a peer can
/// relate the two.
pub mod clock {
    fn read(clock: libc::clockid_t) -> u64 {
        let mut ts = libc::timespec {
            tv_sec: 0,
            tv_nsec: 0,
        };
        // SAFETY: `ts` is a valid, writable timespec and the clock ids are the constants libc
        // exports for this platform.
        let rc = unsafe { libc::clock_gettime(clock, &mut ts) };
        debug_assert_eq!(rc, 0, "clock_gettime failed");
        (ts.tv_sec as u64) * 1_000_000_000 + ts.tv_nsec as u64
    }

    /// `CLOCK_MONOTONIC`, nanoseconds.
    pub fn monotonic_ns() -> u64 {
        read(libc::CLOCK_MONOTONIC)
    }

    /// `CLOCK_REALTIME`, nanoseconds since the Unix epoch.
    pub fn realtime_ns() -> u64 {
        read(libc::CLOCK_REALTIME)
    }

}
