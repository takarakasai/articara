//! Headless MuJoCo runs of a motion: run a sequence under stated
//! conditions as fast as the CPU allows and get a [`RunRecord`] back — the
//! same record the motion editor keeps for interactive runs, so batch runs
//! (condition sweeps) compare in the same table.

use crate::mjcf::{GroundPlaneCfg, MjcfExportOptions};
use crate::motion::{self, Trajectory};
use crate::motion_run::{PlanSnapshot, RunRecord};
use crate::mujoco_sim::MujocoSim;
use crate::robot::{RobotModel, Sequence};

/// How the robot is held.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Support {
    /// Free base on a flat ground plane at z = 0 (the base is lifted so
    /// the lowest geometry touches it).
    Ground,
    /// Base welded in place: a hanging test for limb motions.
    Fixed,
}

/// A push on a link during the motion.
#[derive(Clone, Debug, PartialEq)]
pub struct Push {
    /// Link to push; `None` = the root link.
    pub link: Option<String>,
    /// Plan time at which it starts (s).
    pub at: f64,
    /// World-frame force (N).
    pub force: [f64; 3],
    pub duration: f64,
}

/// Motor and controller effects real hardware has and the plain sim
/// doesn't. With a model set, [`simulate`] runs its own joint PD each
/// physics step (the same law as the built-in Position mode:
/// `kp·(q* − q) + kv·(q̇* − q̇)`) and passes the result through these
/// before it reaches the joint.
#[derive(Clone, Debug, PartialEq)]
pub struct MotorModel {
    /// Loop delay (s): sensing, bus and driver time. Where it bites is set
    /// by [`Self::pd_on_motor`].
    pub latency: f64,
    /// Where the joint PD runs. `true`: in the servo itself (Dynamixel-
    /// style), fast and local, so the delay only postpones the targets the
    /// host sends. `false`: on the host, which reads the joints and sends
    /// torques (direct-drive / QDD style), so the delay sits inside the
    /// feedback loop and can destabilise it.
    pub pd_on_motor: bool,
    /// No-load speed as a multiple of each joint's `velocity` limit. The
    /// torque a DC motor can deliver falls linearly with speed —
    /// `effort` at standstill, 0 at no-load speed when driving, more
    /// when braking — so fast moves have less torque than the flat limit
    /// suggests. `None` = flat `effort` limit at any speed.
    pub no_load_speed: Option<f64>,
    /// Coulomb friction in the joint (gearbox, bearings) as a fraction of
    /// its `effort`; always opposes motion.
    pub friction: f64,
}

impl MotorModel {
    /// No effects: the custom loop alone (for comparison with the
    /// built-in controller).
    pub fn ideal() -> Self {
        Self { latency: 0.0, pd_on_motor: false, no_load_speed: None, friction: 0.0 }
    }

    /// A typical small-robot servo with its own PD: 5 ms command delay,
    /// torque gone at the rated speed, friction 5 % of stall torque.
    pub fn typical_servo() -> Self {
        Self { latency: 0.005, pd_on_motor: true, no_load_speed: Some(1.0), friction: 0.05 }
    }

    /// The same motor driven in torque mode by a host-side PD: the 5 ms
    /// delay is inside the feedback loop.
    pub fn typical_torque_mode() -> Self {
        Self { pd_on_motor: false, ..Self::typical_servo() }
    }

    fn label(&self) -> String {
        let mut parts = Vec::new();
        if self.latency > 0.0 {
            let path = if self.pd_on_motor { "command" } else { "feedback" };
            parts.push(format!("{path} latency {:.0} ms", self.latency * 1e3));
        }
        if let Some(s) = self.no_load_speed {
            parts.push(format!("τ–ω line @{s:.2}×v"));
        }
        if self.friction > 0.0 {
            parts.push(format!("joint friction {:.0}%", self.friction * 100.0));
        }
        if parts.is_empty() { "ideal motors".into() } else { parts.join(", ") }
    }

    /// Torque range `[lo, hi]` a motor of stall torque `effort` and rated
    /// speed `velocity` can deliver at joint speed `qd`.
    pub fn torque_range(&self, effort: f64, velocity: f64, qd: f64) -> (f64, f64) {
        match self.no_load_speed {
            Some(s) if s > 0.0 && velocity > 0.0 && effort > 0.0 => {
                let w0 = s * velocity;
                let hi = (effort * (1.0 - qd / w0)).clamp(-effort, effort);
                let lo = (-effort * (1.0 + qd / w0)).clamp(-effort, effort);
                (lo, hi)
            }
            _ => (-effort, effort),
        }
    }
}

/// Conditions of one run. The defaults describe a nominal robot on a
/// rubber-on-lab-floor ground with its motors' torque limits enforced.
#[derive(Clone, Debug, PartialEq)]
pub struct RunConditions {
    pub support: Support,
    /// Start pose held before the sequence (s): lets a legged robot land.
    pub settle: f64,
    /// Recording continues this long after the sequence ends (s).
    pub tail: f64,
    /// Sliding friction coefficient of every contact.
    pub ground_friction: f64,
    /// Scale on every joint's PD gains (`actuator_kp` / `actuator_kv`).
    pub kp_scale: f64,
    pub kv_scale: f64,
    /// Scale on every joint's passive damping.
    pub damping_scale: f64,
    /// Scale on every joint's torque limit (`effort`), e.g. 0.8 for weak or
    /// hot motors. Only meaningful with `enforce_limits`.
    pub effort_scale: f64,
    /// Clamp commands to the motors' torque limits, as real motors do.
    pub enforce_limits: bool,
    pub push: Option<Push>,
    /// Physics step (s); `None` = MuJoCo's default.
    pub timestep: Option<f64>,
    /// Hardware motor / controller effects; `None` = the built-in
    /// controller with a flat torque limit.
    pub motor: Option<MotorModel>,
}

impl Default for RunConditions {
    fn default() -> Self {
        Self {
            support: Support::Ground,
            settle: 1.0,
            tail: 0.5,
            ground_friction: 0.7,
            kp_scale: 1.0,
            kv_scale: 1.0,
            damping_scale: 1.0,
            effort_scale: 1.0,
            enforce_limits: true,
            push: None,
            timestep: None,
            motor: None,
        }
    }
}

impl RunConditions {
    /// Short description listing only what differs from the defaults,
    /// e.g. `"MuJoCo, on ground, μ 0.4, kp×0.8"`.
    pub fn label(&self) -> String {
        let d = Self::default();
        let mut parts = vec![
            "MuJoCo".to_string(),
            match self.support {
                Support::Ground => "on ground".into(),
                Support::Fixed => "fixed base".into(),
            },
        ];
        let mut scale = |name: &str, v: f64, dv: f64| {
            if (v - dv).abs() > 1e-9 {
                parts.push(format!("{name}×{v:.2}"));
            }
        };
        scale("kp", self.kp_scale, d.kp_scale);
        scale("kv", self.kv_scale, d.kv_scale);
        scale("damping", self.damping_scale, d.damping_scale);
        scale("effort", self.effort_scale, d.effort_scale);
        if self.support == Support::Ground && (self.ground_friction - d.ground_friction).abs() > 1e-9 {
            parts.push(format!("μ {:.2}", self.ground_friction));
        }
        if !self.enforce_limits {
            parts.push("no torque limits".into());
        }
        if let Some(p) = &self.push {
            let f = (p.force[0].powi(2) + p.force[1].powi(2) + p.force[2].powi(2)).sqrt();
            parts.push(format!("push {f:.0} N @ {:.2}s", p.at));
        }
        if let Some(dt) = self.timestep {
            parts.push(format!("dt {:.1} ms", dt * 1e3));
        }
        if let Some(m) = &self.motor {
            parts.push(m.label());
        }
        parts.join(", ")
    }
}

/// One condition to vary in a sweep, with the values to try.
#[derive(Clone, Debug, PartialEq)]
pub enum SweepAxis {
    GroundFriction(Vec<f64>),
    KpScale(Vec<f64>),
    KvScale(Vec<f64>),
    DampingScale(Vec<f64>),
    EffortScale(Vec<f64>),
    /// Push magnitudes (N) along `direction` (normalised), on the root link
    /// at plan time `at` for `duration`.
    Push { magnitudes: Vec<f64>, direction: [f64; 3], at: f64, duration: f64 },
    /// Motor model fields, each applied on top of nominal's motor model
    /// (or [`MotorModel::ideal`]): loop latency (s), no-load speed (×
    /// `velocity`), joint friction (fraction of `effort`).
    Latency(Vec<f64>),
    /// The same latencies with the PD on the servo (command delay only).
    ServoLatency(Vec<f64>),
    NoLoadSpeed(Vec<f64>),
    JointFriction(Vec<f64>),
}

/// One-factor-at-a-time sweep: `nominal` first, then `nominal` with each
/// value of each axis applied alone. (A full grid grows multiplicatively;
/// varying one factor at a time tells which one breaks the motion.)
pub fn one_at_a_time(nominal: &RunConditions, axes: &[SweepAxis]) -> Vec<RunConditions> {
    let mut out = vec![nominal.clone()];
    for axis in axes {
        let variants: Vec<RunConditions> = match axis {
            SweepAxis::GroundFriction(v) => v.iter().map(|&x| RunConditions { ground_friction: x, ..nominal.clone() }).collect(),
            SweepAxis::KpScale(v) => v.iter().map(|&x| RunConditions { kp_scale: x, ..nominal.clone() }).collect(),
            SweepAxis::KvScale(v) => v.iter().map(|&x| RunConditions { kv_scale: x, ..nominal.clone() }).collect(),
            SweepAxis::DampingScale(v) => v.iter().map(|&x| RunConditions { damping_scale: x, ..nominal.clone() }).collect(),
            SweepAxis::EffortScale(v) => v.iter().map(|&x| RunConditions { effort_scale: x, ..nominal.clone() }).collect(),
            SweepAxis::Push { magnitudes, direction, at, duration } => {
                let n = (direction[0].powi(2) + direction[1].powi(2) + direction[2].powi(2)).sqrt().max(1e-12);
                magnitudes
                    .iter()
                    .map(|&m| RunConditions {
                        push: Some(Push {
                            link: None,
                            at: *at,
                            force: direction.map(|d| d / n * m),
                            duration: *duration,
                        }),
                        ..nominal.clone()
                    })
                    .collect()
            }
            SweepAxis::Latency(v) => v.iter().map(|&x| with_motor(nominal, |m| m.latency = x)).collect(),
            SweepAxis::ServoLatency(v) => v
                .iter()
                .map(|&x| {
                    with_motor(nominal, |m| {
                        m.latency = x;
                        m.pd_on_motor = true;
                    })
                })
                .collect(),
            SweepAxis::NoLoadSpeed(v) => v.iter().map(|&x| with_motor(nominal, |m| m.no_load_speed = Some(x))).collect(),
            SweepAxis::JointFriction(v) => v.iter().map(|&x| with_motor(nominal, |m| m.friction = x)).collect(),
        };
        // Skip values equal to nominal (already run).
        out.extend(variants.into_iter().filter(|c| c != nominal));
    }
    out
}

fn with_motor(nominal: &RunConditions, f: impl FnOnce(&mut MotorModel)) -> RunConditions {
    let mut m = nominal.motor.clone().unwrap_or_else(MotorModel::ideal);
    f(&mut m);
    RunConditions { motor: Some(m), ..nominal.clone() }
}

/// Run `seq` from `start_q` under `cond` and record it (plan time: 0 = the
/// sequence starts at the joints — for an on-board-PD servo, one command
/// latency after the host sends it). The model is not modified.
pub fn simulate(
    model: &RobotModel,
    seq: &Sequence,
    start_q: &[f64],
    cond: &RunConditions,
    name: impl Into<String>,
) -> Result<RunRecord, String> {
    let duration = Trajectory::from_sequence(model, seq, start_q)?.duration();
    let anim = motion::keyframe_animation(model, seq, start_q, cond.settle)?;

    let mut work = model.clone();
    for j in &mut work.joints {
        j.actuator_kp *= cond.kp_scale;
        j.actuator_kv *= cond.kv_scale;
        j.joint_damping *= cond.damping_scale;
        j.effort *= cond.effort_scale;
    }
    work.joint_positions = start_q.to_vec();
    work.rebuild_misarta_model();

    let opts = MjcfExportOptions {
        base_pos: None,
        ground_plane: (cond.support == Support::Ground).then_some(GroundPlaneCfg {
            z: 0.0,
            half_size: 5.0,
            roll: 0.0,
            pitch: 0.0,
        }),
        base_locked_axes: [cond.support == Support::Fixed; 6],
        bake_actuator_limits: cond.enforce_limits,
        bake_joint_position_limits: cond.enforce_limits,
        default_friction: [cond.ground_friction, 0.005, 0.0001],
        timestep: cond.timestep,
        ..Default::default()
    };
    let mut sim = MujocoSim::new(&work, opts)?;
    let dt = sim.timestep();
    let end = cond.settle + duration + cond.tail;
    let frames = (end / dt).ceil() as usize;
    sim.set_trace_max(frames + 10);
    if cond.motor.is_none() {
        sim.start_sequence(anim.clone(), seq.name.clone());
    }
    // Custom loop state: joints it drives, and commands in flight.
    let movable = motion::movable_joints(&work);
    let delay = cond.motor.as_ref().map_or(0, |m| (m.latency / dt).round() as usize);
    let mut in_flight: std::collections::VecDeque<Vec<f64>> = std::collections::VecDeque::new();

    let push_link = cond.push.as_ref().map(|p| p.link.clone().unwrap_or_else(|| work.root_link.clone()));
    let mut pushed = false;
    for k in 0..frames {
        if let (Some(p), Some(link), false) = (&cond.push, &push_link, pushed) {
            if k as f64 * dt >= cond.settle + p.at {
                sim.apply_external_force(link, p.force, [0.0; 3], p.duration);
                pushed = true;
            }
        }
        if let Some(motor) = &cond.motor {
            let t = k as f64 * dt;
            let state: Vec<Option<(f64, f64)>> = work.joints.iter().map(|j| sim.joint_q_qd(&j.name)).collect();
            let pd = |t: f64, state: &[Option<(f64, f64)>]| {
                let (q_ref, qd_ref) = (anim.evaluate(t.max(0.0)), anim.evaluate_velocity(t.max(0.0)));
                let mut cmd = vec![0.0; work.joints.len()];
                for &ji in &movable {
                    if let Some((q, qd)) = state[ji] {
                        let j = &work.joints[ji];
                        cmd[ji] = j.actuator_kp * (q_ref[ji] - q) + j.actuator_kv * (qd_ref[ji] - qd);
                    }
                }
                cmd
            };
            let mut tau = if motor.pd_on_motor {
                // The servo closes its loop on the live state; only the
                // targets arrive late.
                pd(t - delay as f64 * dt, &state)
            } else {
                // The host's torque, computed from what it read, reaches
                // the joint `delay` steps later (held at 0 until then).
                in_flight.push_back(pd(t, &state));
                if in_flight.len() > delay { in_flight.pop_front().unwrap_or_default() } else { vec![0.0; work.joints.len()] }
            };
            for &ji in &movable {
                let Some((_, qd)) = state[ji] else { continue };
                let j = &work.joints[ji];
                if cond.enforce_limits && j.effort > 0.0 {
                    let (lo, hi) = motor.torque_range(j.effort, j.velocity, qd);
                    tau[ji] = tau[ji].clamp(lo, hi);
                }
                // Coulomb friction, smoothed through zero speed.
                tau[ji] -= motor.friction * j.effort * (qd / 0.05).clamp(-1.0, 1.0);
            }
            sim.set_wbc_torques(&tau);
        }
        sim.step_n_frames(&mut work, 1, cond.enforce_limits);
    }

    let (mut times, mut q, mut qd, mut tau, mut base_z, mut tilt) =
        (Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new(), Vec::new());
    // Plan time 0 is when the motion starts at the joint. A servo that
    // runs its own PD gets each target `latency` late and follows it that
    // late — expected, not a tracking error — so its record starts then.
    let start = cond.settle
        + cond.motor.as_ref().filter(|m| m.pd_on_motor).map_or(0.0, |m| (m.latency / dt).round() * dt);
    for f in sim.trace().filter(|f| f.time >= start) {
        times.push(f.time - start);
        q.push(f.q.clone());
        qd.push(f.qvel.clone());
        tau.push(f.tau.clone());
        base_z.push(f.base_pos.map_or(f64::NAN, |p| p[2]));
        tilt.push(f.base_quat.map_or(f64::NAN, |[_, x, y, _]| (1.0 - 2.0 * (x * x + y * y)).clamp(-1.0, 1.0).acos()));
    }
    if times.is_empty() {
        return Err("MuJoCo run recorded no samples".into());
    }
    Ok(RunRecord::from_rows(
        model,
        name,
        seq.name.clone(),
        cond.label(),
        times,
        &q,
        Some(&qd),
        Some(&tau),
        Some(base_z),
        Some(tilt),
        Some(PlanSnapshot::capture(model, seq, start_q)),
    ))
}
