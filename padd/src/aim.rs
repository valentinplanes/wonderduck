//! Head drive as a third-person "aim" (strafe) mode: the head is the camera.
//!
//! The right stick aims the head; the body turns to face where the head looks while the head
//! turns back by the same amount, so the gaze stays put in the world; the left stick moves
//! relative to the head's view (up = toward where it looks, sideways = strafe). Game engines
//! call this "use controller rotation yaw" / strafe mode, as opposed to orienting the body to
//! its movement.
//!
//! Angles here are the head yaw joint's sense: radians, positive to the left, like `vyaw`.
//! Stick values keep padd's convention: forward and right positive.

use duck_control::hx::encode_position;

const HEAD_YAW_JOINT: usize = 7;

/// How strongly the body follows the head. Hardware knobs: the gait tracks `vyaw` loosely and
/// the head's travel is ±90°, so these are tuned on the robot, not derived.
#[derive(Debug, Clone, Copy, clap::Args)]
pub struct AimParams {
    /// Head yaw (rad) the body ignores in head drive, so a glance does not turn the robot.
    #[arg(long = "aim-deadband", default_value_t = 0.10)]
    pub deadband: f64,
    /// Head yaw (rad) at which the body turns at full speed toward the head.
    #[arg(long = "aim-full-turn", default_value_t = 0.70)]
    pub full_turn: f64,
}

/// Encoder counts per radian of head yaw, signed as the joint encodes it.
fn counts_per_rad() -> f64 {
    let at = |radians| f64::from(encode_position(HEAD_YAW_JOINT, radians).unwrap_or(2048));
    (at(1.0) - at(-1.0)) / 2.0
}

/// Encoder counts that turn the head `radians` further left.
pub fn yaw_counts(radians: f64) -> f64 {
    radians * counts_per_rad()
}

/// The trunk's heading in the IMU world frame, from a scalar-first quaternion.
pub fn body_yaw([w, x, y, z]: [f64; 4]) -> f64 {
    (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z))
}

/// `a - b` folded into (-π, π], so a heading crossing ±π is a small step, not a full turn.
pub fn heading_change(a: f64, b: f64) -> f64 {
    let d = (a - b).rem_euclid(std::f64::consts::TAU);
    if d > std::f64::consts::PI { d - std::f64::consts::TAU } else { d }
}

/// Stick input (forward, right, relative to the head) → body (forward, strafe right, turn right)
/// in padd's stick convention, with the turn that brings the body round to the head.
pub fn drive(forward: f64, right: f64, head_yaw: f64, params: &AimParams) -> (f64, f64, f64) {
    let (sin, cos) = head_yaw.sin_cos();
    let body_forward = forward * cos + right * sin;
    let body_right = right * cos - forward * sin;
    let excess = head_yaw.abs() - params.deadband;
    let follow = if excess > 0.0 {
        (excess / (params.full_turn - params.deadband).max(1e-6)).min(1.0) * head_yaw.signum()
    } else {
        0.0
    };
    // Head left (positive) needs a left turn, which is a negative stick turn.
    (body_forward, body_right, -follow)
}

/// Raw [pitch, yaw] for the head at `pitch` counts and `offset` rad of yaw from centre.
pub fn lead_head_position(pitch: u16, offset: f64) -> [u16; 2] {
    let centre = f64::from(encode_position(HEAD_YAW_JOINT, 0.0).unwrap_or(2048));
    let (min, max) = duck_control::hx::MANUAL_HEAD_POSITION_LIMITS[1];
    [pitch, (centre + yaw_counts(offset)).round().clamp(f64::from(min), f64::from(max)) as u16]
}

/// Where the duck looks, relative to its trunk: the third-person camera.
///
/// The right stick moves the gaze at a rate (yaw and pitch together, with an expo curve for
/// fine aim). It is sent as a `robot.look` point, so robotd's head IK (the MJCF the policies
/// train on) picks the head joints and the walking policy keeps its balance. The neck takes
/// part of every look up or down, the head the rest: eyes and head lead, the neck follows,
/// the body (see [`drive`]) turns last.
#[derive(Debug, Default, Clone, Copy)]
pub struct Gaze {
    /// Azimuth, rad, positive left.
    pub yaw: f64,
    /// Elevation, rad, positive up.
    pub pitch: f64,
}

/// Standing neck angle at which the head looks level (MJCF; head_pitch 0.343 then).
const NECK_LEVEL: f64 = 0.349;
/// Share of a look up or down the neck carries.
const NECK_SHARE: f64 = 0.5;
/// MJCF neck travel, rad.
const NECK_RANGE: (f64, f64) = (-130.0 * std::f64::consts::PI / 180.0, 55.0 * std::f64::consts::PI / 180.0);
/// How far the gaze may go: head yaw travel, and from the floor ahead to the sky.
const YAW_LIMIT: f64 = 1.4;
const PITCH_RANGE: (f64, f64) = (-0.8, 1.2);
/// Full-deflection gaze rates, rad/s.
const YAW_RATE: f64 = 2.0;
const PITCH_RATE: f64 = 1.5;

impl Gaze {
    /// `stick` = [right, up], each -1..1 after the deadzone.
    pub fn steer(&mut self, [right, up]: [f64; 2], dt: f64) {
        let expo = |v: f64| v * v.abs();
        self.yaw = (self.yaw - expo(right) * YAW_RATE * dt).clamp(-YAW_LIMIT, YAW_LIMIT);
        self.pitch = (self.pitch + expo(up) * PITCH_RATE * dt).clamp(PITCH_RANGE.0, PITCH_RANGE.1);
    }

    /// This gaze moved by `[yaw, pitch]` rad, within the gaze's limits.
    pub fn offset(self, [yaw, pitch]: [f64; 2]) -> Self {
        Self {
            yaw: (self.yaw + yaw).clamp(-YAW_LIMIT, YAW_LIMIT),
            pitch: (self.pitch + pitch).clamp(PITCH_RANGE.0, PITCH_RANGE.1),
        }
    }

    /// Hold the gaze still in the world while the trunk turns by `body_turn` rad (left +).
    pub fn counter_turn(&mut self, body_turn: f64) {
        self.yaw = (self.yaw - body_turn).clamp(-YAW_LIMIT, YAW_LIMIT);
    }

    /// Head joints for this gaze, solved by the same IK as robotd's `robot.look` (which only
    /// answers requests, not the notification stream padd sends).
    pub fn head(&self) -> duck_ipc_proto::HeadParams {
        static FK: std::sync::LazyLock<kinematics::head::HeadFk> =
            std::sync::LazyLock::new(kinematics::head::HeadFk::alpha);
        // From the camera at the standing pose, 2 m out, so a level gaze is the level head.
        static EYE: std::sync::LazyLock<[f64; 3]> =
            std::sync::LazyLock::new(|| FK.camera_in_trunk_cv2([NECK_LEVEL, 0.343, 0.0, 0.0]).pos);
        let look = self.look();
        let target = [EYE[0] + 2.0 * look.x, EYE[1] + 2.0 * look.y, EYE[2] + 2.0 * look.z];
        let [neck_pitch, head_pitch, head_yaw, head_roll] =
            FK.look_at(target, look.neck_pitch).joints;
        duck_ipc_proto::HeadParams { neck_pitch, head_pitch, head_yaw, head_roll, raw_position: None }
    }

    /// The gaze direction (unit vector, trunk frame) and the neck angle.
    pub fn look(&self) -> duck_ipc_proto::LookParams {
        let (sp, cp) = self.pitch.sin_cos();
        let (sy, cy) = self.yaw.sin_cos();
        duck_ipc_proto::LookParams {
            x: cp * cy,
            y: cp * sy,
            z: sp,
            neck_pitch: (NECK_LEVEL + NECK_SHARE * self.pitch).clamp(NECK_RANGE.0, NECK_RANGE.1),
        }
    }
}

/// Head-first turning ("look-at" lead): when a turn is asked for, the head swings toward it
/// first and the body's turn ramps in as the head gets there; when the turn ends the head
/// eases back to centre (overlapping action). Normal drive only; aim mode has its own follow.
#[derive(Debug, Default)]
pub struct HeadLead {
    /// Current head yaw offset, rad, positive left.
    yaw: f64,
}

/// Head yaw at a full turn command, rad.
pub const LEAD_YAW: f64 = 0.5;
/// How fast the head swings into the turn and back, rad/s (the servo is far quicker than the gait).
const LEAD_RATE: f64 = 3.0;
const RETURN_RATE: f64 = 1.2;

impl HeadLead {
    /// `turn` in stick sense (right positive). Returns the head yaw offset (None once settled at
    /// centre, so the head is left alone) and the factor (0..1) to scale the body's turn by.
    pub fn update(&mut self, turn: f64, dt: f64) -> (Option<f64>, f64) {
        let target = -turn.clamp(-1.0, 1.0) * LEAD_YAW;
        let rate = if target == 0.0 { RETURN_RATE } else { LEAD_RATE };
        let step = rate * dt.max(0.0);
        self.yaw += (target - self.yaw).clamp(-step, step);
        let gate = if target == 0.0 {
            1.0
        } else {
            // The body starts once the head has led part of the way, and only toward the head.
            let along = self.yaw * target.signum();
            (along / (target.abs() * 0.6)).clamp(0.0, 1.0)
        };
        let settled = target == 0.0 && self.yaw.abs() < 1e-3;
        if settled {
            self.yaw = 0.0;
        }
        ((!settled).then_some(self.yaw), gate)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const P: AimParams = AimParams { deadband: 0.1, full_turn: 0.7 };

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    #[test]
    fn head_centred_is_plain_driving_without_turn() {
        assert_eq!(drive(1.0, 0.5, 0.0, &P), (1.0, 0.5, 0.0));
    }

    #[test]
    fn a_glance_inside_the_deadband_does_not_turn() {
        assert_eq!(drive(0.0, 0.0, 0.08, &P).2, 0.0);
        assert_eq!(drive(0.0, 0.0, -0.08, &P).2, 0.0);
    }

    #[test]
    fn body_turns_toward_the_head_and_saturates() {
        // Head left → turn left (negative stick turn); head right → turn right.
        assert!(close(drive(0.0, 0.0, 0.4, &P).2, -0.5));
        assert!(close(drive(0.0, 0.0, -0.4, &P).2, 0.5));
        assert_eq!(drive(0.0, 0.0, 1.5, &P).2, -1.0);
    }

    #[test]
    fn forward_follows_the_view() {
        // Looking 90° left, "forward" is the body's left: strafe right is -1.
        let (f, r, _) = drive(1.0, 0.0, std::f64::consts::FRAC_PI_2, &P);
        assert!(close(f, 0.0) && close(r, -1.0));
        // Looking 90° left, "right" of the view is the body's forward.
        let (f, r, _) = drive(0.0, 1.0, std::f64::consts::FRAC_PI_2, &P);
        assert!(close(f, 1.0) && close(r, 0.0));
    }

    #[test]
    fn yaw_counts_sign() {
        // The yaw servo counts up to the right (HX direction -1), so left is fewer counts.
        assert!(yaw_counts(0.3) < 0.0);
    }

    #[test]
    fn heading_change_wraps() {
        assert!(close(heading_change(3.1, -3.1), 3.1 + 3.1 - std::f64::consts::TAU));
        assert!(close(heading_change(0.2, 0.1), 0.1));
    }

    #[test]
    fn head_leads_then_body_follows_then_head_returns() {
        let mut lead = HeadLead::default();
        // Idle: nothing to send, body unaffected.
        assert_eq!(lead.update(0.0, 0.02), (None, 1.0));
        // Turn right: head goes right (negative) first, body held back at the start.
        let (yaw, gate) = lead.update(1.0, 0.02);
        assert!(yaw.unwrap() < 0.0 && gate < 0.5);
        for _ in 0..20 {
            lead.update(1.0, 0.02);
        }
        let (yaw, gate) = lead.update(1.0, 0.02);
        assert!(close(yaw.unwrap(), -LEAD_YAW) && gate == 1.0);
        // Release: head eases back and is then left alone.
        let (yaw, _) = lead.update(0.0, 0.02);
        assert!(yaw.unwrap() > -LEAD_YAW && yaw.unwrap() < 0.0);
        for _ in 0..50 {
            lead.update(0.0, 0.02);
        }
        assert_eq!(lead.update(0.0, 0.02).0, None);
    }

    #[test]
    fn gaze_moves_both_axes_with_expo_and_limits() {
        let mut g = Gaze::default();
        g.steer([0.5, 0.5], 0.1);
        // Half deflection is a quarter rate: fine aim near the centre.
        assert!(close(g.yaw, -0.25 * YAW_RATE * 0.1) && close(g.pitch, 0.25 * PITCH_RATE * 0.1));
        for _ in 0..100 {
            g.steer([1.0, 1.0], 0.1);
        }
        assert_eq!((g.yaw, g.pitch), (-YAW_LIMIT, PITCH_RANGE.1));
        // Looking up raises the neck; the look point is above the trunk.
        let look = g.look();
        assert!(look.z > 0.9 && look.neck_pitch > NECK_LEVEL);
        assert!(close(Gaze::default().look().neck_pitch, NECK_LEVEL));
        // Level gaze is the standing head pose; looking up tips the head back (pitch down).
        let level = Gaze::default().head();
        assert!((level.head_pitch - 0.343).abs() < 0.05, "{level:?}");
        let right = Gaze { yaw: -1.2, pitch: 0.0 }.head();
        assert!(right.head_yaw < -1.0, "{right:?}");
        let sky = g.head();
        assert!(sky.neck_pitch > 0.8 && sky.head_pitch < level.head_pitch, "{sky:?}");
    }

    #[test]
    fn body_yaw_of_a_quarter_turn_left() {
        let h = std::f64::consts::FRAC_PI_4;
        assert!(close(body_yaw([h.cos(), 0.0, 0.0, h.sin()]), std::f64::consts::FRAC_PI_2));
    }
}
