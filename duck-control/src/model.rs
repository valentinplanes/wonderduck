//! The robot, as data.
//!
//! One variant — **alpha** — because that is the only robot that exists. Every shipped
//! policy is `alpha_*`; v1/v1.5/v1.6 are history. A second revision becomes a second set
//! of tables, which is honest until there is a second robot to generalise from.
//!
//! The numeric values here are lifted from `microduck_runtime`'s `motor.rs`, where they
//! were measured against hardware rather than derived. Re-deriving them from a datasheet
//! is exactly the kind of change that looks right and walks wrong.

/// Left leg (5) · neck/head/mouth (5) · right leg (5).
pub const NUM_JOINTS: usize = 15;

/// HX servo IDs, indexed as [`JOINT_NAMES`].
pub const JOINT_IDS: [u8; NUM_JOINTS] = [
    20, 21, 22, 23, 24, // left leg
    30, 31, 32, 33, 34, // neck, head, mouth
    10, 11, 12, 13, 14, // right leg
];

/// Optional HX wing servos and their raw position limits in action files.
pub const ACCESSORY_SERVO_IDS: [u8; 2] = [35, 36];
pub const ACCESSORY_SERVO_LIMITS: [(u16, u16); ACCESSORY_SERVO_IDS.len()] =
    [(683, 2048), (2048, 3413)];

/// Joint names, from the protocol crate — the wire indexes `joints` and `targets`
/// positionally, so that order and this one cannot be allowed to drift apart. The
/// assertion below is what makes "cannot" true.
pub use duck_ipc_proto::JOINT_NAMES;

const _: () = assert!(JOINT_NAMES.len() == NUM_JOINTS);

/// The mouth is absent from every alpha policy — they are all 61-D observation, 14-action,
/// and the action vector skips this index. Named so that omission is deliberate rather
/// than an off-by-one someone has to rediscover.
pub const MOUTH_INDEX: usize = 9;

/// Home pose. The trunk sits ~5 mm further forward than the v1.5 pose so the CoM is over
/// the ankle axis; the old pose biased the robot backwards.
///
/// Must match `HOME_FRAME` in the training env — a policy is trained against these angles
/// and observes joint positions *relative* to them, so a discrepancy here is a constant
/// offset on 14 observation slots.
pub const DEFAULT_POSITION: [f64; NUM_JOINTS] = [
    0.0,     // left_hip_yaw
    -0.0873, // left_hip_roll
    -0.4579, // left_hip_pitch
    -0.0049, // left_knee
    0.4530,  // left_ankle
    0.3491,  // neck_pitch
    0.3491,  // head_pitch
    0.0,     // head_yaw
    0.0,     // head_roll
    0.0,     // mouth
    0.0,     // right_hip_yaw
    0.0873,  // right_hip_roll
    0.4579,  // right_hip_pitch
    0.0049,  // right_knee
    -0.4530, // right_ankle
];

/// Rest pose: where a seated robot settles with its torque off.
///
/// The shutdown eases the joints here from the policy's seat before cutting torque. The seat
/// the sitstand network holds is not where the robot comes to rest once nothing holds it, so
/// cutting torque straight from the seat let the robot sag forward. Arriving here first, it
/// is already where it would fall to on the recorded robot. This robot's measured travel
/// takes precedence: bound the endpoint before interpolation and close the mouth at rest.
/// Stability of the bounded pose still requires hardware validation.
pub const REST_POSITION: [f64; NUM_JOINTS] = bound_rest_position([
    0.3129,  // left_hip_yaw
    0.4050,  // left_hip_roll
    -0.2338, // left_hip_pitch
    1.5493,  // left_knee
    0.5522,  // left_ankle
    0.9572,  // neck_pitch
    83.0 * std::f64::consts::PI / 180.0, // head_pitch
    -0.0129, // head_yaw
    -0.0522, // head_roll
    -0.0121, // mouth
    0.0353,  // right_hip_yaw
    -0.5660, // right_hip_roll
    0.2853,  // right_hip_pitch
    -1.4696, // right_knee
    -0.4096, // right_ankle
]);

const fn bound_rest_position(mut position: [f64; NUM_JOINTS]) -> [f64; NUM_JOINTS] {
    let mut i = 0;
    while i < NUM_JOINTS {
        let (lower, upper) = JOINT_LIMITS[i];
        if position[i] < lower {
            position[i] = lower;
        } else if position[i] > upper {
            position[i] = upper;
        }
        i += 1;
    }
    position[MOUTH_INDEX] = MOUTH_CLOSED;
    position
}

/// Mouth travel, radians, as the servo counts it is sent as.
///
/// The mouth is not part of any policy — every alpha network is 14 actions with this joint
/// skipped — so these two numbers and [`mouth_target`] are the whole of mouth control.
///
/// Calibration: the servo counts 4096 per turn and the mouth's zero is closed, so
/// `present_position` 2048 is the shut jaw and 1600 is the jaw wide open — 448 counts,
/// 39.375°.
///
/// The HX joint direction is negative: a positive opening angle lowers the encoder count.
/// A negative opening angle would drive past the closed stop instead.
///
/// ponytail: per-unit calibration knob. Commanding exactly 2048 made this duck's beak servo
/// push against its closed stop forever (it rests at 2036–2047 under load, reports `moving`
/// in 235/239 frames, 2.5–3.4 % load: the buzz). Closed is therefore commanded ~14 counts open
/// of 2048 (0.022 rad, raw ≈ 2034), just past where the shut beak really sits. Re-measure on
/// another duck: watch `servo_status[9]` with the beak shut and set this just past its raw.
pub const MOUTH_CLOSED: f64 = 0.022;
pub const MOUTH_OPEN: f64 = 39.375 * std::f64::consts::PI / 180.0;

/// How far past straight a knee may be commanded backward, in degrees (see `JOINT_LIMITS`).
/// ponytail: one value for every duck; per-unit if another duck's stop sits elsewhere.
pub const KNEE_BACKWARD_DEG: f64 = 4.0;

/// Mechanical travel for every joint, indexed as [`JOINT_NAMES`].
///
/// The policy joints use the shared training ranges except for robot-specific bounds on
/// left hip yaw, head pitch, head yaw, right hip yaw and the knees. Mouth travel remains
/// independently measured because it is absent from the policy.
/// All normal motor writes pass through [`crate::safety::Safety`] before the bus.
pub const JOINT_LIMITS: [(f64, f64); NUM_JOINTS] = [
    ( // left_hip_yaw
        -26.0 * std::f64::consts::PI / 180.0,
        30.0 * std::f64::consts::PI / 180.0,
    ),
    ( // left_hip_roll
        -40.0 * std::f64::consts::PI / 180.0,
        26.0 * std::f64::consts::PI / 180.0,
    ),
    ( // left_hip_pitch
        -110.0 * std::f64::consts::PI / 180.0,
        43.0 * std::f64::consts::PI / 180.0,
    ),
    ( // left_knee
        // Bent backward, the real knee stops near straight (+0.8° measured standing), but
        // the training model lets it go to -70°, and the walking policy asks for -17° when
        // standing: the servo then pushed against the stop nonstop and reached 80 °C.
        // 4° past the stop keeps the leg locked straight without that fight.
        -KNEE_BACKWARD_DEG * std::f64::consts::PI / 180.0,
        74.0 * std::f64::consts::PI / 180.0,
    ),
    ( // left_ankle
        -83.0 * std::f64::consts::PI / 180.0,
        70.0 * std::f64::consts::PI / 180.0,
    ),
    ( // neck_pitch
        -130.0 * std::f64::consts::PI / 180.0,
        55.0 * std::f64::consts::PI / 180.0,
    ),
    ( // head_pitch
        -90.0 * std::f64::consts::PI / 180.0,
        90.0 * std::f64::consts::PI / 180.0,
    ),
    ( // head_yaw
        -120.0 * std::f64::consts::PI / 180.0,
        120.0 * std::f64::consts::PI / 180.0,
    ),
    ( // head_roll
        -17.0 * std::f64::consts::PI / 180.0,
        17.0 * std::f64::consts::PI / 180.0,
    ),
    (MOUTH_CLOSED, MOUTH_OPEN),
    ( // right_hip_yaw
        -30.0 * std::f64::consts::PI / 180.0,
        20.0 * std::f64::consts::PI / 180.0,
    ),
    ( // right_hip_roll
        -26.0 * std::f64::consts::PI / 180.0,
        40.0 * std::f64::consts::PI / 180.0,
    ),
    ( // right_hip_pitch
        -43.0 * std::f64::consts::PI / 180.0,
        110.0 * std::f64::consts::PI / 180.0,
    ),
    ( // right_knee
        -74.0 * std::f64::consts::PI / 180.0,
        KNEE_BACKWARD_DEG * std::f64::consts::PI / 180.0, // same as left_knee, mirrored
    ),
    ( // right_ankle
        -70.0 * std::f64::consts::PI / 180.0,
        83.0 * std::f64::consts::PI / 180.0,
    ),
];

/// Joint angle for a mouth opening fraction. 0 is closed, 1 is fully open; anything outside
/// is clamped rather than fed to a servo as an out-of-travel target.
pub fn mouth_target(open: f64) -> f64 {
    let open = if open.is_finite() {
        open.clamp(0.0, 1.0)
    } else {
        0.0
    };
    MOUTH_CLOSED + open * (MOUTH_OPEN - MOUTH_CLOSED)
}

/// Shared IMU address on the HX motor bus.
pub const IMU_DXL_ID: u8 = 200;

pub const BAUD_RATE: u32 = 1_000_000;

/// Index of a joint by name. Linear scan over 15 entries, used at startup and in tests.
pub fn joint_index(name: &str) -> Option<usize> {
    JOINT_NAMES.iter().position(|n| *n == name)
}

// ── battery ──────────────────────────────────────────────────────────────────
//
// There is no fuel gauge and no ADC. The only measurement available is what the servos
// report as their own supply, which is the pack
// seen through the bus — so it sags under load and recovers when the robot stands still.
// That is why the span below is *usable-under-load*, not the cell chemistry's range.
//
// The span is a statement about the *rail*, and it holds because that rail is the pack: the
// servos are fed the 2S battery, not a regulated 5 V. A servo on a bench supply reads its own
// supply voltage like any other, so 5 V lands under `BATTERY_EMPTY_V` and maps to 0% — the
// mapping working as defined rather than a fault to chase. Anything that regulates the servo
// rail has to move these two constants with it.

/// Full charge: the pack is a Hiwonder `7.4 V 2200 mAh 10C` 2S LiPo, charged to 8.4 V
/// (4.20 V a cell) by the bundled `8.4 V 2 A` charger.
pub const BATTERY_FULL_V: f64 = 8.4;

/// The sag floor: below this (3.30 V a cell) the robot starts struggling, well before the
/// pack's own protection trips. Empty for our purposes, not empty for the cells'.
pub const BATTERY_EMPTY_V: f64 = 6.6;

/// LiPo cell voltage → state of charge, %. The usual resting discharge curve for LiPo
/// cells: flat between ~3.75 and 3.95 V, steep at both ends, so a straight line reads the
/// middle of the pack badly (7.42 V is ~25%, not 51%).
const LIPO_CELL_CURVE: [(f64, f64); 11] = [
    (3.30, 0.0), (3.60, 10.0), (3.70, 20.0), (3.75, 30.0), (3.79, 40.0), (3.83, 50.0),
    (3.87, 60.0), (3.92, 70.0), (4.00, 80.0), (4.10, 90.0), (4.20, 100.0),
];
const CELLS: f64 = 2.0;

/// Fraction of a pack, 0–100, for a bus voltage.
///
/// Piecewise-linear on [`LIPO_CELL_CURVE`] per cell. The bus voltage sags a little under
/// load (no current sensor to correct for it), so a walking duck reads a few percent low and
/// recovers at rest. It lives here rather than in `robotd` so there is one mapping.
///
/// A non-finite or non-positive reading is 0 — those mean "no answer from the bus", and the
/// caller is expected to report that as unknown rather than to display this number.
pub fn battery_percent(volts: f64) -> f64 {
    if !volts.is_finite() || volts <= 0.0 {
        return 0.0;
    }
    let cell = volts / CELLS;
    let (first, last) = (LIPO_CELL_CURVE[0], LIPO_CELL_CURVE[LIPO_CELL_CURVE.len() - 1]);
    if cell <= first.0 {
        return first.1;
    }
    if cell >= last.0 {
        return last.1;
    }
    LIPO_CELL_CURVE
        .windows(2)
        .find(|w| cell <= w[1].0)
        .map(|w| w[0].1 + (cell - w[0].0) / (w[1].0 - w[0].0) * (w[1].1 - w[0].1))
        .unwrap_or(last.1)
}

#[cfg(test)]
mod battery_tests {
    use super::*;

    #[test]
    fn lipo_curve_ends_middle_and_garbage() {
        assert_eq!(battery_percent(8.4), 100.0);
        assert_eq!(battery_percent(9.0), 100.0);
        assert_eq!(battery_percent(BATTERY_EMPTY_V), 0.0);
        assert_eq!(battery_percent(5.0), 0.0);
        assert_eq!(battery_percent(f64::NAN), 0.0);
        assert!((battery_percent(7.66) - 50.0).abs() < 1e-9);
        let p = battery_percent(7.42);
        assert!(p > 20.0 && p < 30.0, "{p}");
        // Monotonic.
        let mut last = -1.0;
        for mv in (6500..8500).step_by(10) {
            let p = battery_percent(f64::from(mv) / 1000.0);
            assert!(p >= last);
            last = p;
        }
    }
}
