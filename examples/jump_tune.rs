//! Tune namiashi's `jump` for the real robot: search crouch depth and
//! timing for the highest jump that stays within the motors' limits.
//!
//! Tuned on the hardware-faithful models `namiashi_3p3_hip.misa` and
//! `namiashi_3p3_prop.misa` (3.3 kg as built, knee through its 9:14
//! reduction: 2.33 N·m, 21.5 rad/s — see `rescale_mass.py`), which bracket
//! where the legs' mass sits; a candidate must pass on **both**, and its
//! jump counts as the lower of the two. (`namiashi.misa` is the 2.4 kg CAD
//! export with a too-fast knee, so it isn't used.)
//!
//! Every candidate is a sequence `crouch → extend → tuck → land` built from
//! the fixture's own poses (scaled), run headless in MuJoCo on the ground
//! with the motors' torque limits enforced (`articara::motion_sim`). A
//! candidate is *feasible* when its plan breaks no joint range / velocity
//! limit and the run passes the motion editor's criteria (no fall, tracking
//! within bounds, no limit issues during the motion). Among feasible ones
//! the highest jump wins — measured as the lowest point of the robot's
//! geometry above the ground (from the recorded joint angles and base
//! height), not as base height, since the start pose on straight legs is
//! the tallest of all. The winner is then swept over friction, gains,
//! motor torque and pushes (scaled to the robot's weight).
//!
//! Runs use a typical servo (`MotorModel::typical_servo`: PD on board,
//! 5 ms command delay, torque–speed line, 5 % friction) as nominal, since
//! namiashi's joints are position servos.
//!
//! Three results: `jump_hw` (tracking ≤ 15° — with the torque–speed line
//! nothing jumps tracking ≤ 10°), `jump_hw_high` (tracking
//! ≤ 20° — the push-off saturating the motors, which is normal on hardware,
//! traded for height) and `jump_hw_safe` (tracking ≤ 20°, the takeoff
//! passing the most sweep conditions, then the highest of those: the one
//! to try first on the robot).
//!
//! ```bash
//! cargo xtask run --features mujoco --example jump_tune -- [--write]
//! ```
//!
//! `--check` skips the search and runs the fixtures' current `jump_hw` /
//! `jump_hw_high` through the motor-model sweep (loop latency, torque–speed
//! line, joint friction; `motion_sim::MotorModel`).
//!
//! `--land` keeps the fixtures' takeoffs and only searches what follows:
//! the tuck's speed and the landing (reach out before touchdown, yield into an absorb timed to the
//! touchdown, stand up slowly) for the least motor saturation after the
//! apex; the full search does the same to its winners.
//!
//! `--pareto` prints, instead of choosing, the trade-off between height
//! and robustness (conditions passed) over every feasible takeoff.
//!
//! `--write` puts the sequences (poses `<sequence>_*`) into the two 3.3 kg
//! fixtures, replacing earlier ones, and leaves the original `jump` alone.

use std::collections::BTreeMap;
use std::path::PathBuf;

use articara::motion::{self, Trajectory};
use articara::motion_run::{Criteria, RunSummary, SATURATED};
use articara::motion_sim::{MotorModel, RunConditions, SweepAxis, one_at_a_time, simulate};
use articara::robot::{NamedPose, RobotModel, Sequence, SequenceStep};
use misarta::trajectory::InterpolationKind;

const LEGS: [&str; 4] = ["FL", "FR", "RL", "RR"];

/// Leg pose with thigh / calf angles (hips and arm at 0).
fn leg_pose(name: &str, thigh: f64, calf: f64) -> NamedPose {
    let mut angles = BTreeMap::new();
    for leg in LEGS {
        angles.insert(format!("{leg}_hip_joint"), 0.0);
        angles.insert(format!("{leg}_thigh_joint"), thigh);
        angles.insert(format!("{leg}_calf_joint"), calf);
    }
    angles.insert("arm_pitch_joint".into(), 0.0);
    NamedPose { name: name.into(), angles, duration: 1.0, kind: InterpolationKind::QuinticSmooth }
}

#[derive(Clone, Debug)]
struct Candidate {
    /// Crouch depth as a fraction of the original `constrain_2`
    /// (thigh 1.3, calf −2.6).
    crouch: f64,
    t_crouch: f64,
    /// Pause in the crouch before pushing off (lets the body settle).
    t_hold: f64,
    t_extend: f64,
    extend_kind: InterpolationKind,
    /// Extension target (same scale; the original `extend` is ≈ 0.23).
    extend: f64,
    /// Tuck depth (same scale as `crouch`).
    tuck: f64,
}

/// Seconds for the largest joint move between two poses at `frac` of each
/// joint's velocity limit, for a curve whose peak speed is `peak` × mean.
fn safe_duration(model: &RobotModel, a: &NamedPose, b: &NamedPose, frac: f64, peak: f64) -> f64 {
    a.angles
        .iter()
        .filter_map(|(j, qa)| {
            let qb = b.angles.get(j)?;
            let v = model.joints[*model.joint_map.get(j)?].velocity;
            (v > 0.0).then(|| (qb - qa).abs() * peak / (v * frac))
        })
        .fold(0.0, f64::max)
}

fn peak_factor(kind: InterpolationKind) -> f64 {
    match kind {
        InterpolationKind::Linear => 1.0,
        InterpolationKind::CubicSmooth => 1.5,
        InterpolationKind::QuinticSmooth => 1.875,
    }
}

/// The candidate as poses + sequence named `prefix…`.
fn build(model: &RobotModel, c: &Candidate, prefix: &str) -> (Vec<NamedPose>, Sequence) {
    // `.misa` pose names are identifiers: `_`, not `/`.
    let crouch = leg_pose(&format!("{prefix}_crouch"), 1.3 * c.crouch, -2.6 * c.crouch);
    let extend = leg_pose(&format!("{prefix}_extend"), 1.3 * c.extend, -2.6 * c.extend);
    let tuck = leg_pose(&format!("{prefix}_tuck"), 1.3 * c.tuck, -2.6 * c.tuck);
    // Land in a moderate crouch (knees bent to absorb the impact).
    let land = leg_pose(&format!("{prefix}_land"), 0.5, -1.0);
    // Tuck as fast as the motors allow (80 % of their velocity limit).
    let t_tuck = safe_duration(model, &extend, &tuck, 0.8, peak_factor(InterpolationKind::QuinticSmooth)).max(0.05);
    let step = |pose: &NamedPose, duration: f64, kind| SequenceStep { pose_name: pose.name.clone(), duration, kind };
    let mut steps = vec![step(&crouch, c.t_crouch, InterpolationKind::QuinticSmooth)];
    if c.t_hold > 0.0 {
        steps.push(step(&crouch, c.t_hold, InterpolationKind::Linear));
    }
    steps.push(step(&extend, c.t_extend, c.extend_kind));
    steps.push(step(&tuck, t_tuck, InterpolationKind::QuinticSmooth));
    steps.push(step(&land, 0.4, InterpolationKind::QuinticSmooth));
    (vec![crouch, extend, tuck, land], Sequence { name: prefix.into(), steps })
}

/// Lowest world z of the collision geometry — what actually touches the
/// ground in MuJoCo (visual meshes can sit above the foot spheres and
/// would read as clearance while standing).
fn collision_min_z(model: &RobotModel) -> f64 {
    use articara::robot::GeomData;
    use nalgebra::Point3;
    let tf = model.compute_transforms();
    let mut min = f64::INFINITY;
    for link in &model.links {
        let Some(world) = tf.get(&link.name) else { continue };
        for c in &link.collisions {
            let pose = world * c.origin;
            let pts: Vec<Point3<f32>> = match &c.geometry {
                GeomData::Sphere { radius } => {
                    min = min.min((pose.translation.vector.z - radius) as f64);
                    continue;
                }
                GeomData::Box { hx, hy, hz } => (0..8)
                    .map(|i| {
                        let s = |b: usize| if i >> b & 1 == 1 { 1.0 } else { -1.0 };
                        Point3::new(s(0) * hx, s(1) * hy, s(2) * hz)
                    })
                    .collect(),
                GeomData::Capsule { radius, half_length } => {
                    // Lowest point: the lower cap's centre minus the radius.
                    for z in [*half_length, -half_length] {
                        min = min.min(((pose * Point3::new(0.0, 0.0, z)).z - radius) as f64);
                    }
                    continue;
                }
                GeomData::Cylinder { radius, half_length } => (0..32)
                    .map(|i| {
                        let a = (i % 16) as f32 / 16.0 * std::f32::consts::TAU;
                        let z = if i < 16 { *half_length } else { -half_length };
                        Point3::new(radius * a.cos(), radius * a.sin(), z)
                    })
                    .collect(),
                GeomData::Mesh { mesh, .. } => {
                    mesh.vertices.iter().map(|v| Point3::new(v.x as f32, v.y as f32, v.z as f32)).collect()
                }
            };
            for p in pts {
                min = min.min((pose * p).z as f64);
            }
        }
    }
    min
}

struct Score {
    /// Peak clearance of the robot's lowest point above the ground (m).
    rise: f64,
    plan_issues: usize,
    summary: RunSummary,
    /// Plan time the robot is back on the ground after the apex.
    touchdown: Option<f64>,
    /// Seconds after the apex with some motor at ≥ 95 % torque — how hard
    /// the landing is on the motors.
    land_sat: f64,
}

fn evaluate(model: &RobotModel, seq: &Sequence, start: &[f64], cond: &RunConditions) -> Result<Score, String> {
    let plan = Trajectory::from_sequence(model, seq, start)?;
    let plan_issues = motion::check(model, &motion::sample_series(model, &plan, 0.005)).len();
    let run = simulate(model, seq, start, cond, "c")?;
    let summary = RunSummary::new(model, &run, Some(&plan));
    let z = run.base_z.as_ref().ok_or("no base height")?;
    // Lowest point of the geometry at each sample (base assumed upright —
    // the criteria reject tilted runs anyway), relative to t = 0 when the
    // feet stand on the ground.
    let mut work = model.clone();
    let cols: Vec<Option<usize>> = model.joints.iter().map(|j| run.column(&j.name)).collect();
    let mut clearance = Vec::new();
    for k in (0..run.times.len()).step_by(5) {
        work.joint_positions = cols.iter().map(|c| c.map_or(0.0, |c| run.q[c][k])).collect();
        work.base_transform = nalgebra::Isometry3::translation(0.0, 0.0, z[k]);
        clearance.push((run.times[k], collision_min_z(&work)));
    }
    let ground = clearance.first().map_or(0.0, |c| c.1);
    let rise = clearance.iter().map(|c| c.1 - ground).fold(0.0, f64::max);
    let apex = clearance.iter().max_by(|a, b| a.1.total_cmp(&b.1)).map_or(0.0, |c| c.0);
    let touchdown = (rise > 0.005)
        .then(|| clearance.iter().find(|c| c.0 > apex && c.1 - ground < 0.002).map(|c| c.0))
        .flatten();
    let tau = run.tau.as_ref().ok_or("no torques")?;
    let efforts: Vec<f64> = run.joints.iter().map(|j| model.joint_map.get(j).map_or(0.0, |&i| model.joints[i].effort)).collect();
    let land_sat = (0..run.times.len().saturating_sub(1))
        .filter(|&k| run.times[k] >= apex)
        .filter(|&k| efforts.iter().enumerate().any(|(c, &e)| e > 0.0 && tau[c][k].abs() >= SATURATED * e))
        .map(|k| run.times[k + 1] - run.times[k])
        .sum();
    Ok(Score { rise, plan_issues, summary, touchdown, land_sat })
}

fn kind_name(k: InterpolationKind) -> &'static str {
    match k {
        InterpolationKind::Linear => "lin",
        InterpolationKind::CubicSmooth => "cub",
        InterpolationKind::QuinticSmooth => "qui",
    }
}

/// The tuned sequences and whether each uses the loose (20°) tracking
/// criterion: the highest strict, the highest loose, and the most robust.
const JUMPS: [(&str, bool); 3] = [("jump_hw", false), ("jump_hw_high", true), ("jump_hw_safe", true)];

/// The hardware-faithful models: same robot, the legs' mass placed two ways.
const MODELS: [&str; 2] = ["namiashi_3p3_hip", "namiashi_3p3_prop"];

fn fixture(name: &str) -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join(format!("tests/fixtures/namiashi/{name}.misa"))
}

/// Scores of one sequence on every model.
struct Multi {
    scores: Vec<Score>,
}

impl Multi {
    /// Clearance it reaches on all models.
    fn rise(&self) -> f64 {
        self.scores.iter().map(|s| s.rise).fold(f64::INFINITY, f64::min)
    }
    fn plan_issues(&self) -> usize {
        self.scores.iter().map(|s| s.plan_issues).max().unwrap_or(0)
    }
    fn passes(&self, criteria: &Criteria) -> bool {
        self.plan_issues() == 0 && self.scores.iter().all(|s| s.summary.verdict(criteria).is_empty())
    }
    fn land_sat(&self) -> f64 {
        self.scores.iter().map(|s| s.land_sat).fold(0.0, f64::max)
    }
    fn worst_tracking(&self) -> f64 {
        self.scores.iter().filter_map(|s| s.summary.tracking.first().map(|t| t.1)).fold(0.0, f64::max)
    }
    fn why(&self, criteria: &Criteria) -> String {
        let mut parts = Vec::new();
        if self.plan_issues() > 0 {
            parts.push(format!("{} plan issue(s)", self.plan_issues()));
        }
        for (m, s) in MODELS.iter().zip(&self.scores) {
            let v = s.summary.verdict(criteria);
            if !v.is_empty() {
                parts.push(format!("{}: {}", m.trim_start_matches("namiashi_3p3_"), v.join("; ")));
            }
        }
        if parts.is_empty() { "ok".into() } else { parts.join(" | ") }
    }
}

fn evaluate_all(models: &[RobotModel], poses: &[NamedPose], seq: &Sequence, cond: &RunConditions) -> Result<Multi, String> {
    let scores = models
        .iter()
        .map(|m| {
            let mut m = m.clone();
            m.poses.retain(|p| !poses.iter().any(|q| q.name == p.name));
            m.poses.extend(poses.iter().cloned());
            let start = m.joint_positions.clone();
            evaluate(&m, seq, &start, cond)
        })
        .collect::<Result<_, _>>()?;
    Ok(Multi { scores })
}

/// Remove sequence `name` and the poses named in `poses` from `.misa` text.
fn strip_sequence(text: &str, name: &str, poses: &[String]) -> String {
    let mut out = String::new();
    let mut skip = false;
    let mut block = String::new();
    let flush = |block: &mut String, out: &mut String, skip: bool| {
        if !skip {
            out.push_str(block);
        }
        block.clear();
    };
    let pose_lines: Vec<String> = poses.iter().map(|p| format!("name = \"{p}\"")).collect();
    let seq_name = format!("name = \"{name}\"");
    let mut in_seq = false;
    for line in text.split_inclusive('\n') {
        let header = line.starts_with("[[") || (line.starts_with('[') && !line.starts_with("[pose.angles]") && !line.starts_with("[[sequence.steps]]"));
        if line.starts_with("[[sequence.steps]]") {
            // Steps belong to the sequence above them.
            block.push_str(line);
            continue;
        }
        if header && !line.starts_with("[pose.angles]") {
            flush(&mut block, &mut out, skip);
            skip = false;
            in_seq = line.starts_with("[[sequence]]");
        }
        block.push_str(line);
        let t = line.trim();
        if (!in_seq && pose_lines.iter().any(|l| l == t)) || (in_seq && t == seq_name) {
            skip = true;
        }
    }
    flush(&mut block, &mut out, skip);
    out
}

/// Insert poses + sequence before `[home]` (text edit, so the rest of the
/// file stays byte-identical).
fn insert_sequence(text: &str, poses: &[NamedPose], seq: &Sequence) -> Result<String, String> {
    let kind = |k: InterpolationKind| format!("{k:?}");
    let mut pose_block = String::new();
    for p in poses {
        pose_block.push_str(&format!("[[pose]]\nname = \"{}\"\nduration = {:?}\nkind = \"{}\"\n\n[pose.angles]\n", p.name, p.duration, kind(p.kind)));
        for (j, q) in &p.angles {
            pose_block.push_str(&format!("{j} = {q:?}\n"));
        }
        pose_block.push('\n');
    }
    let mut seq_block = format!("[[sequence]]\nname = \"{}\"\n\n", seq.name);
    for st in &seq.steps {
        seq_block.push_str(&format!(
            "[[sequence.steps]]\npose_name = \"{}\"\nduration = {:?}\nkind = \"{}\"\n\n",
            st.pose_name, st.duration, kind(st.kind)
        ));
    }
    let at_seq = text.find("[[sequence]]").ok_or("no [[sequence]] in the fixture")?;
    let at_home = text.find("[home]").ok_or("no [home] in the fixture")?;
    Ok(format!("{}{pose_block}{}{seq_block}{}", &text[..at_seq], &text[at_seq..at_home], &text[at_home..]))
}

/// Hardware effects the plain sweep doesn't have, one at a time, plus all
/// of them together at typical values.
/// How the robot comes down: legs reach out before touchdown (better
/// leverage, more stroke), yield into `absorb` from just before touchdown
/// (riding the impact down instead of stopping it), then stand up slowly.
#[derive(Clone, Debug)]
struct Landing {
    /// Tuck speed: fraction of the joints' velocity limit. A servo with a
    /// torque–speed line lags a fast tuck (harmless in the air, but it is
    /// the run's worst tracking error).
    tuck_speed: f64,
    /// Leg extension held for touchdown (crouch scale).
    reach: f64,
    /// Deepest point of the absorb (crouch scale).
    absorb: f64,
    t_absorb: f64,
    /// When the absorb starts, relative to the touchdown seen in the probe run.
    offset: f64,
    t_recover: f64,
}

/// Steps before the tuck: the takeoff `tune_landing` keeps.
fn takeoff(seq: &Sequence) -> Vec<SequenceStep> {
    let end = seq.steps.iter().position(|s| s.pose_name.ends_with("_tuck")).unwrap_or(seq.steps.len());
    seq.steps[..end].to_vec()
}

/// `takeoff` + tuck + the landing; `hold` = seconds in `reach` before the absorb.
fn with_landing(model: &RobotModel, name: &str, base: &[NamedPose], up: &[SequenceStep], l: &Landing, hold: f64) -> (Vec<NamedPose>, Sequence) {
    let tuck = base.iter().find(|p| p.name == format!("{name}_tuck")).expect("tuck pose");
    let last = up.last().and_then(|s| base.iter().find(|p| p.name == s.pose_name)).expect("takeoff pose");
    let t_tuck = safe_duration(model, last, tuck, l.tuck_speed, peak_factor(InterpolationKind::QuinticSmooth)).max(0.05);
    let reach = leg_pose(&format!("{name}_reach"), 1.3 * l.reach, -2.6 * l.reach);
    let absorb = leg_pose(&format!("{name}_absorb"), 1.3 * l.absorb, -2.6 * l.absorb);
    let land = leg_pose(&format!("{name}_land"), 0.5, -1.0);
    let t_reach = safe_duration(model, tuck, &reach, 0.8, peak_factor(InterpolationKind::QuinticSmooth)).max(0.05);
    let step = |pose: &NamedPose, duration: f64, kind| SequenceStep { pose_name: pose.name.clone(), duration, kind };
    let mut steps = up.to_vec();
    steps.push(step(tuck, t_tuck, InterpolationKind::QuinticSmooth));
    steps.push(step(&reach, t_reach, InterpolationKind::QuinticSmooth));
    if hold > 0.005 {
        steps.push(step(&reach, hold, InterpolationKind::Linear));
    }
    steps.push(step(&absorb, l.t_absorb, InterpolationKind::CubicSmooth));
    steps.push(step(&land, l.t_recover, InterpolationKind::QuinticSmooth));
    let mut poses: Vec<NamedPose> = base.iter().filter(|p| p.name == tuck.name || up.iter().any(|s| s.pose_name == p.name)).cloned().collect();
    poses.extend([reach, absorb, land]);
    (poses, Sequence { name: name.into(), steps })
}

/// Search the landing of `name` (takeoff unchanged) for the least motor
/// saturation after the apex; robustness over `conds` decides among the
/// best five. Returns the poses and sequence, or None if nothing passes.
fn tune_landing(
    models: &[RobotModel],
    name: &str,
    base: &[NamedPose],
    seq: &Sequence,
    criteria: &Criteria,
    nominal: &RunConditions,
    conds: &[RunConditions],
) -> Result<Option<(Vec<NamedPose>, Sequence)>, String> {
    let up = takeoff(seq);
    let up_end: f64 = up.iter().map(|s| s.duration).sum();
    let before = evaluate_all(models, base, seq, nominal)?;
    println!(
        "\n{name} landing — now: clearance {:.1} mm, saturated {:.2} s after the apex — {}",
        before.rise() * 1e3,
        before.land_sat(),
        before.why(criteria)
    );
    let mut results = Vec::new();
    let mut fails: BTreeMap<String, usize> = BTreeMap::new();
    for (tuck_speed, reach) in [0.8, 0.6, 0.45].into_iter().flat_map(|v| [0.3, 0.4, 0.5].map(|r| (v, r))) {
        // Probe: hold the reach long enough to see where the feet touch down.
        let probe = Landing { tuck_speed, reach, absorb: 0.5, t_absorb: 0.3, offset: 0.0, t_recover: 0.5 };
        let (poses, pseq) = with_landing(&models[0], name, base, &up, &probe, 0.6);
        let p = evaluate_all(models, &poses, &pseq, nominal)?;
        let tds: Vec<f64> = p.scores.iter().filter_map(|s| s.touchdown).collect();
        if tds.len() != models.len() {
            println!("  tuck {tuck_speed} reach {reach}: no touchdown seen, skipped");
            continue;
        }
        let td = tds.iter().sum::<f64>() / tds.len() as f64;
        // Tuck + reach.
        let t_reach = pseq.steps[up.len()].duration + pseq.steps[up.len() + 1].duration;
        for absorb in [0.5, 0.6, 0.75] {
            for t_absorb in [0.06, 0.1, 0.2] {
                let mut holds = Vec::new();
                for offset in [-0.04, -0.02, 0.0, 0.02] {
                    // Touchdown before the reach ends: offsets alike.
                    let hold = (td + offset - up_end - t_reach).max(0.0);
                    if holds.iter().any(|h: &f64| (h - hold).abs() < 1e-3) {
                        continue;
                    }
                    holds.push(hold);
                    for t_recover in [0.6] {
                        let l = Landing { tuck_speed, reach, absorb, t_absorb, offset, t_recover };
                        let (poses, cseq) = with_landing(&models[0], name, base, &up, &l, hold);
                        let m = evaluate_all(models, &poses, &cseq, nominal)?;
                        if !m.passes(criteria) {
                            *fails.entry(m.why(criteria)).or_insert(0usize) += 1;
                        } else if m.rise() < 0.9 * before.rise() {
                            *fails.entry(format!("clearance {:.1} mm < 90 %", m.rise() * 1e3)).or_insert(0) += 1;
                        } else {
                            results.push((l, hold, m));
                        }
                    }
                }
            }
        }
    }
    let mut fails: Vec<_> = fails.into_iter().collect();
    fails.sort_by(|a, b| b.1.cmp(&a.1));
    for (why, n) in fails.iter().take(4) {
        println!("  {n:4} fail: {why}");
    }
    results.sort_by(|a, b| a.2.land_sat().total_cmp(&b.2.land_sat()));
    println!("  {} landings pass (clearance ≥ 90 % of now); least saturated:", results.len());
    println!("  tuck reach absorb t_abs offset t_rec  hold | sat s  clear mm  track°");
    for (l, hold, m) in results.iter().take(5) {
        println!(
            "  {:4.2} {:5.2} {:6.2} {:5.2} {:6.2} {:5.2} {:5.2} | {:5.2} {:9.1} {:7.1}",
            l.tuck_speed,
            l.reach,
            l.absorb,
            l.t_absorb,
            l.offset,
            l.t_recover,
            hold,
            m.land_sat(),
            m.rise() * 1e3,
            m.worst_tracking().to_degrees()
        );
    }
    // Conditions failed (labels) over both models.
    let robust = |poses: &[NamedPose], s: &Sequence| -> Result<Vec<String>, String> {
        let mut failed = Vec::new();
        for c in conds {
            let r = evaluate_all(models, poses, s, c)?;
            if !r.scores.iter().all(|s| s.summary.verdict(criteria).is_empty()) {
                failed.push(format!("{} ({})", c.label(), r.why(criteria)));
            }
        }
        Ok(failed)
    };
    let now = robust(base, seq)?;
    for f in &now {
        println!("  now fails: {f}");
    }
    // Per tuck speed, the 3 least saturated distinct shapes (offset
    // variants of one shape behave alike).
    let mut shapes: Vec<&(Landing, f64, Multi)> = Vec::new();
    for r in &results {
        let same_speed = shapes.iter().filter(|q| q.0.tuck_speed == r.0.tuck_speed).count();
        let dup = shapes.iter().any(|q| {
            q.0.tuck_speed == r.0.tuck_speed && q.0.reach == r.0.reach && q.0.absorb == r.0.absorb && q.0.t_absorb == r.0.t_absorb
        });
        if same_speed < 3 && !dup {
            shapes.push(r);
        }
    }
    let mut best: Option<(usize, f64, Vec<String>, Vec<NamedPose>, Sequence)> = None;
    for (l, hold, m) in shapes {
        let (poses, s) = with_landing(&models[0], name, base, &up, l, *hold);
        let failed = robust(&poses, &s)?;
        let pass = conds.len() - failed.len();
        println!("  robustness {pass}/{}: {l:?} hold {hold:.2} — sat {:.2} s", conds.len(), m.land_sat());
        if best.as_ref().is_none_or(|b| (pass, -m.land_sat()) > (b.0, -b.1)) {
            best = Some((pass, m.land_sat(), failed, poses, s));
        }
    }
    let Some((pass, sat, failed, poses, s)) = best else {
        println!("  none feasible");
        return Ok(None);
    };
    let now = conds.len() - now.len();
    println!(
        "  chosen: saturated {sat:.2} s after the apex (was {:.2}), {pass}/{n} conditions pass (was {now}/{n})",
        before.land_sat(),
        n = conds.len()
    );
    for f in &failed {
        println!("    fails: {f}");
    }
    if pass < now {
        println!("  less robust than now: kept the current landing");
        return Ok(None);
    }
    for st in &s.steps {
        println!("    step {:<22} {:.3} s {:?}", st.pose_name, st.duration, st.kind);
    }
    Ok(Some((poses, s)))
}

fn motor_conditions() -> Vec<RunConditions> {
    let mut conds = one_at_a_time(
        &RunConditions::default(),
        &[
            SweepAxis::ServoLatency(vec![0.005, 0.010, 0.020]),
            SweepAxis::Latency(vec![0.002, 0.005, 0.010]),
            SweepAxis::NoLoadSpeed(vec![1.0, 1.5]),
            SweepAxis::JointFriction(vec![0.05, 0.10]),
        ],
    );
    conds.push(RunConditions { motor: Some(MotorModel::typical_servo()), ..Default::default() });
    conds.push(RunConditions { motor: Some(MotorModel::typical_torque_mode()), ..Default::default() });
    conds
}

fn check(models: &[RobotModel], strict: &Criteria, loose: &Criteria) -> Result<(), String> {
    for (name, criteria) in JUMPS.map(|(n, loose_tracking)| (n, if loose_tracking { loose } else { strict })) {
        let seq = models[0].sequences.iter().find(|s| s.name == name).ok_or(format!("no {name}"))?.clone();
        println!("{name} (tracking ≤ {:.0}°):", criteria.max_tracking.to_degrees());
        for cond in motor_conditions() {
            let r = evaluate_all(models, &[], &seq, &cond)?;
            let ok = r.scores.iter().all(|s| s.summary.verdict(criteria).is_empty());
            println!(
                "  {:<70} clearance {:5.1} mm  track {:5.1}°  {}",
                cond.label(),
                r.rise() * 1e3,
                r.worst_tracking().to_degrees(),
                if ok { "✔".to_string() } else { format!("✖ {}", r.why(criteria)) }
            );
        }
    }
    Ok(())
}

fn main() -> Result<(), String> {
    let models: Vec<RobotModel> = MODELS.iter().map(|m| RobotModel::from_misa(&fixture(m))).collect::<Result<_, _>>()?;
    // ≤ 15°: under a typical servo's torque–speed line no candidate
    // tracks within the default 10° — the push-off loses torque to speed.
    let strict = Criteria { max_tracking: 15f64.to_radians(), ..Criteria::default() };
    let loose = Criteria { max_tracking: 20f64.to_radians(), ..strict.clone() };
    // namiashi's servos run their PD on board: tune for a typical one
    // (5 ms command delay, torque–speed line, 5 % joint friction).
    let nominal = RunConditions { motor: Some(MotorModel::typical_servo()), ..Default::default() };
    if std::env::args().any(|a| a == "--check") {
        return check(&models, &strict, &loose);
    }

    let weight = models[0].links.iter().map(|l| l.inertial.mass).sum::<f64>() * 9.80665;
    let axes = [
        SweepAxis::GroundFriction(vec![0.4, 1.0]),
        SweepAxis::KpScale(vec![0.7, 1.4]),
        SweepAxis::KvScale(vec![0.5, 2.0]),
        SweepAxis::DampingScale(vec![0.0, 3.0]),
        SweepAxis::EffortScale(vec![0.8, 0.9]),
        // 0.2 and 0.4 × body weight for 0.1 s, mid-crouch.
        SweepAxis::Push { magnitudes: vec![0.2 * weight, 0.4 * weight], direction: [1.0, 0.0, 0.0], at: 0.3, duration: 0.1 },
        // Servo spread: slower bus, weaker or stronger torque–speed line.
        SweepAxis::ServoLatency(vec![0.010, 0.020]),
        SweepAxis::NoLoadSpeed(vec![0.8, 1.5]),
        SweepAxis::JointFriction(vec![0.10]),
    ];
    let conds = one_at_a_time(&nominal, &axes);

    let mut chosen = Vec::new();
    if std::env::args().any(|a| a == "--land") {
        for (name, criteria) in JUMPS.map(|(n, loose_tracking)| (n, if loose_tracking { &loose } else { &strict })) {
            let Some(seq) = models[0].sequences.iter().find(|s| s.name == name).cloned() else {
                println!("\nno {name} in the fixtures: run the full search");
                continue;
            };
            let base: Vec<NamedPose> = models[0].poses.iter().filter(|p| seq.steps.iter().any(|s| s.pose_name == p.name)).cloned().collect();
            // Kept as is when nothing better.
            let new = tune_landing(&models, name, &base, &seq, criteria, &nominal, &conds)?;
            chosen.push(new.unwrap_or((base, seq)));
        }
        return write(&chosen);
    }

    // Baselines on the real robot: the original jump, and the earlier
    // jump_hw that was tuned on the 2.4 kg CAD model.
    let jump = models[0].sequences.iter().find(|s| s.name == "jump").ok_or("no 'jump'")?.clone();
    let base = evaluate_all(&models, &[], &jump, &nominal)?;
    println!("original jump on the 3.3 kg models: clearance {:.1} mm — {}", base.rise() * 1e3, base.why(&strict));
    let cad = RobotModel::from_misa(&fixture("namiashi"))?;
    if let Some(old) = cad.sequences.iter().find(|s| s.name == "jump_hw") {
        let poses: Vec<NamedPose> = cad.poses.iter().filter(|p| p.name.starts_with("jump_hw_")).cloned().collect();
        let r = evaluate_all(&models, &poses, old, &nominal)?;
        println!("jump_hw tuned on the CAD model, on the 3.3 kg models: clearance {:.1} mm — {}", r.rise() * 1e3, r.why(&strict));
    }

    let mut results = Vec::new();
    for crouch in [0.4, 0.55, 0.7, 0.85] {
        for t_hold in [0.0, 0.3] {
            for extend in [0.23, 0.12, 0.05] {
                for t_extend in [0.1, 0.15, 0.2, 0.3] {
                    for extend_kind in [InterpolationKind::Linear, InterpolationKind::CubicSmooth] {
                        for tuck in [0.5, 0.75] {
                            let c = Candidate { crouch, t_crouch: 0.6, t_hold, t_extend, extend_kind, extend, tuck };
                            let (poses, seq) = build(&models[0], &c, "cand");
                            match evaluate_all(&models, &poses, &seq, &nominal) {
                                Ok(s) => results.push((c, s)),
                                Err(e) => eprintln!("{c:?}: {e}"),
                            }
                        }
                    }
                }
            }
        }
    }

    for (name, criteria) in JUMPS.map(|(n, loose_tracking)| (n, if loose_tracking { &loose } else { &strict })) {
        let mut ok: Vec<&(Candidate, Multi)> = results.iter().filter(|(_, m)| m.passes(criteria)).collect();
        ok.sort_by(|a, b| b.1.rise().total_cmp(&a.1.rise()));
        println!(
            "\n{name}: tracking ≤ {:.0}° — {} of {} candidates pass on both models",
            criteria.max_tracking.to_degrees(),
            ok.len(),
            results.len()
        );
        println!("  crouch  hold   ext  t_ext kind tuck | clear mm (hip/prop)  track°");
        for (c, m) in ok.iter().take(6) {
            println!(
                "  {:5.2} {:5.2} {:5.2} {:6.2} {:>4} {:4.2} | {:6.1} ({:.1}/{:.1}) {:7.1}",
                c.crouch,
                c.t_hold,
                c.extend,
                c.t_extend,
                kind_name(c.extend_kind),
                c.tuck,
                m.rise() * 1e3,
                m.scores[0].rise * 1e3,
                m.scores[1].rise * 1e3,
                m.worst_tracking().to_degrees()
            );
        }
        if std::env::args().any(|a| a == "--pareto") {
            // Height vs robustness over every feasible takeoff.
            let mut front: Vec<(usize, f64, &Candidate)> = Vec::new();
            for (c, m) in &ok {
                let (poses, seq) = build(&models[0], c, name);
                let mut pass = 0;
                for cond in &conds {
                    pass += evaluate_all(&models, &poses, &seq, cond)?.scores.iter().all(|s| s.summary.verdict(criteria).is_empty()) as usize;
                }
                front.push((pass, m.rise(), c));
            }
            front.sort_by(|a, b| (b.0, b.1).partial_cmp(&(a.0, a.1)).unwrap());
            println!("  pareto (conditions passed of {} vs clearance):", conds.len());
            let mut best_rise = f64::NEG_INFINITY;
            for (pass, rise, c) in &front {
                if *rise > best_rise {
                    best_rise = *rise;
                    println!("    {pass:2}  {:5.1} mm  {c:?}", rise * 1e3);
                }
            }
            continue;
        }
        // Robustness decides among the 6 highest: conditions × both models;
        // jump_hw_safe is the most robust of all, then the highest.
        let mut ranked = Vec::new();
        for (c, m) in ok.iter().take(if name == "jump_hw_safe" { usize::MAX } else { 6 }) {
            let (poses, seq) = build(&models[0], c, name);
            let mut pass = 0;
            let mut lines = Vec::new();
            for cond in &conds {
                let r = evaluate_all(&models, &poses, &seq, cond)?;
                let ok = r.scores.iter().all(|s| s.summary.verdict(criteria).is_empty());
                pass += ok as usize;
                lines.push(format!(
                    "    {:<45} clearance {:5.1} mm  {}",
                    cond.label(),
                    r.rise() * 1e3,
                    if ok { "✔".to_string() } else { format!("✖ {}", r.why(criteria)) }
                ));
            }
            ranked.push((pass, m.rise(), c.clone(), lines));
        }
        ranked.sort_by(|a, b| (b.0, b.1).partial_cmp(&(a.0, a.1)).unwrap());
        let Some((pass, rise, best, lines)) = ranked.into_iter().next() else {
            println!("  none feasible");
            continue;
        };
        println!("  chosen ({pass}/{} conditions pass on both models, clearance {:.1} mm): {best:?}", conds.len(), rise * 1e3);
        for l in lines {
            println!("{l}");
        }
        let (poses, seq) = build(&models[0], &best, name);
        for st in &seq.steps {
            println!("    step {:<22} {:.3} s {:?}", st.pose_name, st.duration, st.kind);
        }
        // Then soften its landing.
        chosen.push(tune_landing(&models, name, &poses, &seq, criteria, &nominal, &conds)?.unwrap_or((poses, seq)));
    }
    write(&chosen)
}

/// With `--write`: put `chosen` into the 3.3 kg fixtures.
fn write(chosen: &[(Vec<NamedPose>, Sequence)]) -> Result<(), String> {
    if std::env::args().any(|a| a == "--write") {
        for m in MODELS {
            let path = fixture(m);
            let mut text = std::fs::read_to_string(&path).map_err(|e| e.to_string())?;
            let old = RobotModel::from_misa(&path)?;
            let rewritten = |n: &str| chosen.iter().any(|c| c.1.name == n);
            // Poses still used by sequences that are not rewritten stay.
            let kept: Vec<&str> =
                old.sequences.iter().filter(|s| !rewritten(&s.name)).flat_map(|s| s.steps.iter().map(|st| st.pose_name.as_str())).collect();
            for (poses, seq) in chosen {
                let mut stale: Vec<String> = old
                    .sequences
                    .iter()
                    .filter(|s| s.name == seq.name)
                    .flat_map(|s| s.steps.iter().map(|st| st.pose_name.clone()))
                    .filter(|p| !kept.contains(&p.as_str()))
                    .collect();
                stale.extend(poses.iter().map(|p| p.name.clone()));
                stale.sort();
                stale.dedup();
                text = strip_sequence(&text, &seq.name, &stale);
                text = insert_sequence(&text, poses, seq)?;
            }
            std::fs::write(&path, &text).map_err(|e| e.to_string())?;
            let check = RobotModel::from_misa(&path)?;
            for (_, seq) in chosen {
                if !check.sequences.iter().any(|s| s.name == seq.name) {
                    return Err(format!("{}: written file lost {}", path.display(), seq.name));
                }
            }
            println!("wrote {} to {}", chosen.iter().map(|c| c.1.name.as_str()).collect::<Vec<_>>().join(", "), path.display());
        }
    }
    Ok(())
}
