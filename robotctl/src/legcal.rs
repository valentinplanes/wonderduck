//! `robotctl legcal`: estimate leg joint zero offsets from a standing recording. Measures and
//! proposes; never moves the robot and never writes a servo.
//!
//! Method: contact-constrained self-calibration (Yamane's flat-foot calibration; arXiv 2609.02306,
//! OmniCalib 2609.19582). While the robot stands still, both soles are flat on a level floor and
//! stay put relative to each other. With wrong zero offsets, the forward kinematics of the
//! measured angles, levelled by the trunk IMU's gravity, breaks that: the soles tilt, sit at
//! different heights, or the foot-to-foot transform changes from one still posture to the next.
//! A damped Gauss-Newton fit finds the 10 leg offsets that restore it, pulled toward zero by a
//! prior, so combinations the data cannot see (nearly parallel hip-pitch/knee/ankle axes mostly
//! show their sum) stay at zero instead of wandering.
//!
//! Force: at standstill a servo's drive duty times its supply voltage is proportional to its
//! current, so to its torque. With the foot Jacobians, joint torques give each foot's contact
//! force up to one common scale, so the left/right weight split.
//!
//! ponytail: leg link masses are ignored in the split (about a third of the weight on this
//! duck), and the IMU mounting is trusted (its own calibration). Add both when the split or the
//! residuals say they matter.

use std::path::Path;

use kinematics::{Model, Pose, Quat};

/// The identified robot model, not the walking policy's: its feet carry the plates' 4.84° mounting
/// roll, which cancels the stand pose's hip roll, so the soles really are flat when standing.
/// The walking model omits it and would put each sole 5° off flat.
fn model() -> &'static Model {
    static MODEL: std::sync::OnceLock<Model> = std::sync::OnceLock::new();
    MODEL.get_or_init(|| Model::parse(include_str!("../../robotd/assets/identified-robot.xml"))
        .expect("bundled identified model parses"))
}

const LEG_JOINTS: [&str; 10] = [
    "left_hip_yaw", "left_hip_roll", "left_hip_pitch", "left_knee", "left_ankle",
    "right_hip_yaw", "right_hip_roll", "right_hip_pitch", "right_knee", "right_ankle",
];
/// HX servo ID per `LEG_JOINTS` entry (duck-control `JOINT_IDS`).
const LEG_SERVO_IDS: [u8; 10] = [20, 21, 22, 23, 24, 10, 11, 12, 13, 14];
/// Register-31 counts per radian: 4096 counts a turn.
const COUNTS_PER_RAD: f64 = 4096.0 / std::f64::consts::TAU;

/// The change to a servo's position correction (register 31) that adds `offset` to its joint's
/// measured angle. Every leg joint reads angle = π − 2π·present/4096 (direction −1), and the
/// servo reports present = physical − correction, so raising the correction by Δ lowers
/// `present` by Δ and raises the angle by Δ/COUNTS_PER_RAD.
/// ponytail: that sign is this servo family's documented behaviour, not yet watched on this
/// duck — check it on one servo (its raw should drop by Δ) before writing the rest.
fn register_31_delta(offset: f64) -> i32 {
    (offset * COUNTS_PER_RAD).round() as i32
}

/// Policies whose stance is still, both feet down.
const STILL_POLICIES: [&str; 2] = ["stand", "velstand"];
/// A posture is a run of frames whose leg joints stay within this of the run's first frame…
const POSTURE_SPREAD_RAD: f64 = 0.01;
/// …for at least this many frames (0.5 s at the monitor's 20 Hz).
const POSTURE_MIN_FRAMES: usize = 10;
/// Prior: offsets are believed within a few degrees of zero.
const PRIOR_SIGMA_RAD: f64 = 0.05;
/// Measurement scales the residuals are divided by.
const TILT_SIGMA_RAD: f64 = 0.01;
const LENGTH_SIGMA_M: f64 = 0.002;
/// Proposals larger than this are refused as a sign of a bad recording, not a bad zero.
const MAX_PROPOSAL_RAD: f64 = 0.10;

#[derive(Clone, Debug)]
pub struct Frame {
    policy: String,
    joints: Vec<f64>,
    gravity: [f64; 3],
    torque: Vec<f64>,
}

#[derive(Clone, Debug)]
pub struct Posture {
    frames: usize,
    /// Every model joint's angle, model order.
    angles: Vec<f64>,
    /// Gravity in the trunk frame, unit.
    gravity: [f64; 3],
    /// load % × volts per leg joint, `LEG_JOINTS` order.
    torque: [f64; 10],
}

pub fn run(path: &Path) -> Result<(), String> {
    let text = std::fs::read_to_string(path).map_err(|error| format!("{}: {error}", path.display()))?;
    let frames: Vec<Frame> = text.lines().filter_map(parse_frame).collect();
    let model = model();
    let postures = postures(model, &frames)?;
    let report = fit(model, &postures)?;
    print!("{}", report.render(&frames, &postures));
    Ok(())
}

/// One `robotctl monitor --json` line.
fn parse_frame(line: &str) -> Option<Frame> {
    let value: serde_json::Value = serde_json::from_str(line).ok()?;
    let p = value.get("params")?;
    let floats = |v: &serde_json::Value| v.as_array().map(|a| a.iter().filter_map(|x| x.as_f64()).collect::<Vec<_>>());
    let joints = floats(p.get("joints")?)?;
    let g = floats(p.get("safety")?.get("gravity")?)?;
    let torque = p.get("servo_status")?.as_array()?.iter()
        .map(|s| Some(s.get("load_percent")?.as_f64()? * s.get("voltage")?.as_f64()?))
        .collect::<Option<Vec<_>>>()?;
    (joints.len() == duck_ipc_proto::JOINT_NAMES.len() && g.len() == 3 && torque.len() == joints.len()).then(|| Frame {
        policy: p.get("policy").and_then(|v| v.as_str()).unwrap_or_default().to_string(),
        joints, gravity: [g[0], g[1], g[2]], torque,
    })
}

fn leg_indices(model: &Model) -> Result<([usize; 10], [usize; 10]), String> {
    let mut wire = [0; 10];
    let mut fk = [0; 10];
    for (i, name) in LEG_JOINTS.iter().enumerate() {
        wire[i] = duck_ipc_proto::JOINT_NAMES.iter().position(|n| n == name).ok_or(format!("{name} not on the wire"))?;
        fk[i] = model.joint_index(name).ok_or(format!("{name} not in the model"))?;
    }
    Ok((wire, fk))
}

/// Still standing stretches, averaged.
fn postures(model: &Model, frames: &[Frame]) -> Result<Vec<Posture>, String> {
    let (wire, _) = leg_indices(model)?;
    let mut runs: Vec<Vec<&Frame>> = Vec::new();
    let mut current: Vec<&Frame> = Vec::new();
    for frame in frames {
        let still = STILL_POLICIES.contains(&frame.policy.as_str());
        let fits = current.first().is_some_and(|first| {
            wire.iter().all(|&j| (frame.joints[j] - first.joints[j]).abs() < POSTURE_SPREAD_RAD)
        });
        if !(still && fits) && !current.is_empty() {
            runs.push(std::mem::take(&mut current));
        }
        if still { current.push(frame); }
    }
    runs.push(current);
    let names: Vec<&str> = model.joint_names().collect();
    let postures: Vec<Posture> = runs.into_iter().filter(|r| r.len() >= POSTURE_MIN_FRAMES).map(|run| {
        let n = run.len() as f64;
        let mean = |f: &dyn Fn(&Frame) -> f64| run.iter().map(|x| f(x)).sum::<f64>() / n;
        let angles = names.iter().map(|name| {
            duck_ipc_proto::JOINT_NAMES.iter().position(|n| n == name).map_or(0.0, |j| mean(&|f| f.joints[j]))
        }).collect();
        let g = [mean(&|f| f.gravity[0]), mean(&|f| f.gravity[1]), mean(&|f| f.gravity[2])];
        let mut torque = [0.0; 10];
        for (i, &j) in wire.iter().enumerate() { torque[i] = mean(&|f| f.torque[j]); }
        Posture { frames: run.len(), angles, gravity: normalize(g), torque }
    }).collect();
    if postures.is_empty() {
        return Err(format!("no still standing stretch of {POSTURE_MIN_FRAMES}+ frames in {} frames: \
            record with `robotctl monitor --json --hz 20` while the robot stands", frames.len()));
    }
    Ok(postures)
}

pub struct Report {
    offsets: [f64; 10],
    before: f64,
    after: f64,
    /// Per offset, how well the data alone pins it (0 = only the prior, 1 = fully measured).
    observed: [f64; 10],
    split: Vec<Option<f64>>,
}

/// Rotation taking the trunk frame to a level world frame (yaw left where it is).
fn level(gravity: [f64; 3]) -> Quat {
    let down = [0.0, 0.0, -1.0];
    let axis = cross(gravity, down);
    let s = norm(axis);
    let c = dot(gravity, down);
    if s < 1e-9 { return if c > 0.0 { Quat::IDENTITY } else { Quat::from_axis_angle([1.0, 0.0, 0.0], std::f64::consts::PI) }; }
    Quat::from_axis_angle(scale(axis, 1.0 / s), s.atan2(c))
}

fn feet(model: &Model, posture: &Posture, fk: &[usize; 10], offsets: &[f64; 10]) -> (Pose, Pose) {
    let mut angles = posture.angles.clone();
    for (i, &j) in fk.iter().enumerate() { angles[j] += offsets[i]; }
    let world = Pose::new([0.0; 3], level(posture.gravity));
    let left = world * model.site_pose(model.site("left_foot").expect("left_foot site"), &angles);
    let right = world * model.site_pose(model.site("right_foot").expect("right_foot site"), &angles);
    (left, right)
}

/// The foot-local axis that points up when the robot stands, picked from the data.
fn sole_normal(foot: Pose) -> [f64; 3] {
    let mut best = [0.0, 0.0, 1.0];
    let mut best_up = f64::MIN;
    for axis in [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]] {
        for sign in [1.0, -1.0] {
            let local = scale(axis, sign);
            let up = foot.quat.rotate(local)[2];
            if up > best_up { best_up = up; best = local; }
        }
    }
    best
}

fn residuals(model: &Model, postures: &[Posture], fk: &[usize; 10], normals: &[[f64; 3]; 2], offsets: &[f64; 10]) -> Vec<f64> {
    let mut r = Vec::new();
    let mut first: Option<(Pose, Quat)> = None;
    for posture in postures {
        let (left, right) = feet(model, posture, fk, offsets);
        for (foot, normal) in [(left, normals[0]), (right, normals[1])] {
            let n = foot.quat.rotate(normal);
            r.push(n[0] / TILT_SIGMA_RAD);
            r.push(n[1] / TILT_SIGMA_RAD);
        }
        r.push((left.pos[2] - right.pos[2]) / LENGTH_SIGMA_M);
        // The right foot in the left foot's frame must not change between postures.
        let inv = left.quat.conjugate();
        let rel_pos = inv.rotate(sub(right.pos, left.pos));
        let rel_rot = inv * right.quat;
        match first {
            None => first = Some((Pose::new(rel_pos, rel_rot), rel_rot)),
            Some((base, _)) => {
                for k in 0..3 { r.push((rel_pos[k] - base.pos[k]) / LENGTH_SIGMA_M); }
                let d = rel_rot * base.quat.conjugate();
                let v = [d.x, d.y, d.z];
                let sign = if d.w < 0.0 { -2.0 } else { 2.0 };
                for k in 0..3 { r.push(sign * v[k] / TILT_SIGMA_RAD); }
            }
        }
    }
    r.extend(offsets.iter().map(|o| o / PRIOR_SIGMA_RAD));
    r
}

fn cost(r: &[f64]) -> f64 { r.iter().map(|x| x * x).sum::<f64>() }

pub fn fit(model: &Model, postures: &[Posture]) -> Result<Report, String> {
    let (_, fk) = leg_indices(model)?;
    let zero = [0.0; 10];
    let (l0, r0) = feet(model, &postures[0], &fk, &zero);
    let normals = [sole_normal(l0), sole_normal(r0)];
    let mut x = zero;
    let mut r = residuals(model, postures, &fk, &normals, &x);
    let before = cost(&r[..r.len() - 10]);
    let mut lambda = 1e-3;
    let mut jtj = [[0.0; 10]; 10];
    for _ in 0..50 {
        let j = jacobian(model, postures, &fk, &normals, &x, &r);
        jtj = [[0.0; 10]; 10];
        let mut jtr = [0.0; 10];
        for row in 0..r.len() {
            for a in 0..10 {
                jtr[a] += j[row][a] * r[row];
                for b in 0..10 { jtj[a][b] += j[row][a] * j[row][b]; }
            }
        }
        let mut damped = jtj;
        for a in 0..10 { damped[a][a] *= 1.0 + lambda; }
        let step = solve(damped, jtr.map(|v| -v)).ok_or("singular normal equations")?;
        let mut trial = x;
        for a in 0..10 { trial[a] += step[a]; }
        let tr = residuals(model, postures, &fk, &normals, &trial);
        if cost(&tr) < cost(&r) {
            let done = norm10(&step) < 1e-7;
            x = trial; r = tr; lambda = (lambda / 3.0).max(1e-9);
            if done { break; }
        } else {
            lambda *= 4.0;
            if lambda > 1e6 { break; }
        }
    }
    // Observability: how much the data shrinks each offset's uncertainty below the prior's
    // (posterior variance = diag((JᵀJ)⁻¹), residuals being in units of their σ). A combination
    // the data cannot see keeps the prior's variance and reads near 0.
    let observed = std::array::from_fn(|a| {
        let mut e = [0.0; 10];
        e[a] = 1.0;
        solve(jtj, e).map_or(0.0, |col| (1.0 - col[a] / (PRIOR_SIGMA_RAD * PRIOR_SIGMA_RAD)).clamp(0.0, 1.0))
    });
    let split = postures.iter().map(|p| weight_split(model, p, &fk, &x)).collect();
    Ok(Report { offsets: x, before, after: cost(&r[..r.len() - 10]), observed, split })
}

fn jacobian(model: &Model, postures: &[Posture], fk: &[usize; 10], normals: &[[f64; 3]; 2], x: &[f64; 10], r: &[f64]) -> Vec<[f64; 10]> {
    let h = 1e-6;
    let mut j = vec![[0.0; 10]; r.len()];
    for a in 0..10 {
        let mut xp = *x;
        xp[a] += h;
        let rp = residuals(model, postures, fk, normals, &xp);
        for row in 0..r.len() { j[row][a] = (rp[row] - r[row]) / h; }
    }
    j
}

/// Left foot's share of the weight from joint torques: τ = Jᵀ·F per leg, F up to a common scale,
/// horizontal forces cancelling. `None` when the legs carry no measurable load.
fn weight_split(model: &Model, posture: &Posture, fk: &[usize; 10], offsets: &[f64; 10]) -> Option<f64> {
    if posture.torque.iter().all(|t| t.abs() < 1.0) { return None; }
    let h = 1e-6;
    let (l0, r0) = feet(model, posture, fk, offsets);
    // Rows: 10 joints + 3 horizontal/vertical balance rows on the 6 unknowns [F_L, F_R].
    let mut a = vec![[0.0; 6]; 0];
    let mut b = Vec::new();
    for i in 0..10 {
        let mut o = *offsets;
        o[i] += h;
        let (l, r) = feet(model, posture, fk, &o);
        let (foot, base, col) = if i < 5 { (l.pos, l0.pos, 0) } else { (r.pos, r0.pos, 3) };
        let mut row = [0.0; 6];
        for k in 0..3 { row[col + k] = (foot[k] - base[k]) / h; }
        a.push(row);
        b.push(posture.torque[i]);
    }
    // Horizontal forces cancel: soft rows, weighted like a typical joint torque.
    let w = posture.torque.iter().map(|t| t.abs()).fold(0.0, f64::max) * 50.0;
    for k in 0..2 {
        let mut row = [0.0; 6];
        row[k] = w; row[3 + k] = w;
        a.push(row); b.push(0.0);
    }
    let mut ata = [[0.0; 6]; 6];
    let mut atb = [0.0; 6];
    for (row, rhs) in a.iter().zip(&b) {
        for p in 0..6 { atb[p] += row[p] * rhs; for q in 0..6 { ata[p][q] += row[p] * row[q]; } }
    }
    let f = solve(ata, atb)?;
    let (left, right) = (f[2], f[5]);
    (left + right).abs().gt(&1e-9).then(|| left / (left + right))
}

fn solve<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    for col in 0..N {
        let pivot = (col..N).max_by(|&i, &j| a[i][col].abs().total_cmp(&a[j][col].abs()))?;
        if a[pivot][col].abs() < 1e-12 { return None; }
        a.swap(col, pivot); b.swap(col, pivot);
        for row in col + 1..N {
            let f = a[row][col] / a[col][col];
            for k in col..N { a[row][k] -= f * a[col][k]; }
            b[row] -= f * b[col];
        }
    }
    let mut x = [0.0; N];
    for row in (0..N).rev() {
        let s: f64 = (row + 1..N).map(|k| a[row][k] * x[k]).sum();
        x[row] = (b[row] - s) / a[row][row];
    }
    Some(x)
}

impl Report {
    fn render(&self, frames: &[Frame], postures: &[Posture]) -> String {
        let mut out = format!("{} frames, {} still standing postures ({} frames used)\n",
            frames.len(), postures.len(), postures.iter().map(|p| p.frames).sum::<usize>());
        out += &format!("fit cost {:.1} -> {:.1} (flat soles, equal height, fixed stance)\n\n", self.before, self.after);
        out += "joint            servo   offset  measured  proposal\n";
        for (i, name) in LEG_JOINTS.iter().enumerate() {
            let deg = self.offsets[i].to_degrees();
            let delta = register_31_delta(self.offsets[i]);
            let verdict = if self.offsets[i].abs() > MAX_PROPOSAL_RAD { "refused: too large, check the recording".into() }
                else if self.observed[i] < 0.5 { "not observed: keep".into() }
                else if delta == 0 || deg.abs() < 0.3 { "fine".into() }
                else { format!("add {delta:+} to register 31") };
            out += &format!("{name:<17} {:>3}  {deg:+6.2}°   {:>5.0}%    {verdict}\n", LEG_SERVO_IDS[i], self.observed[i] * 100.0);
        }
        out += "\nweight on the left foot, per posture (50% is even):\n";
        for (k, split) in self.split.iter().enumerate() {
            out += &match split {
                Some(f) if (-0.1..=1.1).contains(f) => format!("  posture {}: {:.0}%\n", k + 1, f * 100.0),
                Some(_) => format!("  posture {}: loads don't fit a standing robot (friction or a binding joint)\n", k + 1),
                None => format!("  posture {}: no measurable load\n", k + 1),
            };
        }
        out += "\nNothing was written. To apply: in Studio's servo panel, note each servo's current position\n\
                correction (register 31) first, then add the proposed change. Do one servo, check its raw\n\
                position dropped by that many counts, then the rest. Record again to confirm.\n";
        out
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }
fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }
fn norm(a: [f64; 3]) -> f64 { dot(a, a).sqrt() }
fn norm10(a: &[f64; 10]) -> f64 { a.iter().map(|x| x * x).sum::<f64>().sqrt() }
fn scale(a: [f64; 3], s: f64) -> [f64; 3] { [a[0] * s, a[1] * s, a[2] * s] }
fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn normalize(a: [f64; 3]) -> [f64; 3] { scale(a, 1.0 / norm(a).max(1e-12)) }

#[cfg(test)]
mod tests {
    use super::*;

    /// Synthetic standing data with a known zero error: the fit must find it back.
    #[test]
    fn recovers_a_planted_ankle_and_hip_roll_error() {
        let model = model();
        let (_, fk) = leg_indices(model).unwrap();
        let names: Vec<&str> = model.joint_names().collect();
        let stand = |name: &str| match name {
            "left_hip_pitch" => 0.5, "right_hip_pitch" => -0.5,
            "left_knee" => -1.0, "right_knee" => 1.0,
            "left_ankle" => 0.5, "right_ankle" => -0.5,
            _ => 0.0,
        };
        let truth = [0.0, 0.03, 0.0, 0.0, -0.04, 0.0, 0.0, 0.0, 0.0, 0.0];
        // True robot: true angles put both soles flat; the encoders read true − offset.
        let mut postures = Vec::new();
        let mut sole = None;
        for (i, crouch) in [0.0, 0.1, 0.2, -0.1].into_iter().enumerate() {
            let mut angles: Vec<f64> = names.iter().map(|n| stand(n)).collect();
            for (name, k) in [("left_hip_pitch", 1.0), ("left_knee", -2.0), ("left_ankle", 1.0),
                              ("right_hip_pitch", -1.0), ("right_knee", 2.0), ("right_ankle", -1.0)] {
                angles[model.joint_index(name).unwrap()] += k * crouch;
            }
            let _ = i;
            let truth_posture = Posture { frames: 20, angles: angles.clone(), gravity: [0.0, 0.0, -1.0], torque: [0.0; 10] };
            // Gravity as the IMU would see it for this true pose: level the left sole.
            let (l, _) = feet(model, &truth_posture, &fk, &[0.0; 10]);
            let normal = *sole.get_or_insert(sole_normal(l));
            let n = l.quat.rotate(normal);
            let tilt = level(scale(n, -1.0));
            let gravity = tilt.conjugate().rotate([0.0, 0.0, -1.0]);
            let mut measured = angles;
            for (k, &j) in fk.iter().enumerate() { measured[j] -= truth[k]; }
            postures.push(Posture { frames: 20, angles: measured, gravity, torque: [0.0; 10] });
        }
        let report = fit(model, &postures).unwrap();
        assert!(report.after < report.before, "{} !< {}", report.after, report.before);
        // What the data shows (feet tilted and uneven) must be explained: residual near zero.
        assert!(report.after < 1.0, "residual cost {}", report.after);
        // Hip roll is seen directly (sole tilt); the pitch chain only as a combination.
        assert!((report.offsets[1] - truth[1]).abs() < 0.005, "left hip roll {}", report.offsets[1]);
    }

    #[test]
    fn weight_split_is_even_for_mirrored_torques() {
        let model = model();
        let (_, fk) = leg_indices(model).unwrap();
        let names: Vec<&str> = model.joint_names().collect();
        let angles = names.iter().map(|n| match *n {
            "left_knee" => -1.0, "right_knee" => 1.0, "left_hip_pitch" => 0.5, "right_hip_pitch" => -0.5,
            "left_ankle" => 0.5, "right_ankle" => -0.5, _ => 0.0 }).collect();
        let mut posture = Posture { frames: 20, angles, gravity: [0.0, 0.0, -1.0], torque: [0.0; 10] };
        // Torques produced by equal vertical forces on both feet.
        let (l0, r0) = feet(model, &posture, &fk, &[0.0; 10]);
        for i in 0..10 {
            let mut o = [0.0; 10];
            o[i] = 1e-6;
            let (l, r) = feet(model, &posture, &fk, &o);
            let dz = if i < 5 { l.pos[2] - l0.pos[2] } else { r.pos[2] - r0.pos[2] };
            posture.torque[i] = dz / 1e-6 * 30.0;
        }
        let split = weight_split(model, &posture, &fk, &[0.0; 10]).unwrap();
        assert!((split - 0.5).abs() < 0.02, "split {split}");
    }
}

#[cfg(test)]
mod conventions {
    use super::*;

    #[test]
    fn one_degree_is_eleven_counts() {
        assert_eq!(register_31_delta(1f64.to_radians()), 11);
        assert_eq!(register_31_delta(-0.5f64.to_radians()), -6);
    }

    /// The walking policy's default stand pose (duck-control DEFAULT_POSITION, wire order),
    /// levelled: both soles must come out flat and at one height, or the model's angle
    /// conventions differ from what robotd publishes.
    #[test]
    fn default_stand_pose_has_flat_level_feet() {
        const DEFAULT: [f64; 15] = [0.0, -0.0873, -0.4579, -0.0049, 0.4530, 0.3491, 0.3491, 0.0, 0.0,
            0.0, 0.0, 0.0873, 0.4579, 0.0049, -0.4530];
        let model = model();
        let (_, fk) = leg_indices(model).unwrap();
        let angles: Vec<f64> = model.joint_names().map(|n| {
            duck_ipc_proto::JOINT_NAMES.iter().position(|w| *w == n).map_or(0.0, |j| DEFAULT[j])
        }).collect();
        let posture = Posture { frames: 1, angles, gravity: [0.0, 0.0, -1.0], torque: [0.0; 10] };
        let (l, r) = feet(model, &posture, &fk, &[0.0; 10]);
        let (nl, nr) = (l.quat.rotate(sole_normal(l)), r.quat.rotate(sole_normal(r)));
        assert!((l.pos[2] - r.pos[2]).abs() < 1e-3, "feet heights {} vs {}", l.pos[2], r.pos[2]);
        for n in [nl, nr] { assert!(n[0].hypot(n[1]) < 0.01, "sole not flat: {n:?}"); }
    }
}
