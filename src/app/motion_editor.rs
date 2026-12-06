//! Motion editor: a docked bottom panel that puts a sequence on a timeline.
//!
//! Keyframes are the sequence's steps at their absolute times. The
//! playhead previews the motion kinematically (no simulation needed) by
//! driving the model's joint positions; keys are added from the current
//! posture (pose it with the joint sliders or IK first), dragged in time,
//! re-captured or deleted, and each segment's curve can be changed. The
//! plot shows position / velocity / required torque per joint against the
//! joint's limits, and [`articara::motion::check`] lists every interval a
//! real robot couldn't follow. The trajectory exports as CSV.
//!
//! With MuJoCo, "Run in MuJoCo" rebuilds the sim at the start pose, holds
//! it for a settle time, plays the sequence and records the result: the
//! recorded q / q̇ / applied τ overlay the plan, and the same checks run on
//! them — the physical torques include contact, which the plan's
//! fixed-base estimate can't — plus per-joint tracking error and base
//! height / tilt. Edit, run again, compare: the loop before real hardware.
//!
//! Runs are kept per sequence with a snapshot of the plan they executed:
//! overlay any of them, compare their headline numbers in a table, restore
//! the plan of a good one, and save / load them as CSV
//! ([`articara::motion_run`]) — the same format a hardware log can use.

use std::hash::{Hash, Hasher};

use eframe::egui;
use egui_plot::{HLine, Line, LineStyle, MarkerShape, Plot, PlotPoints, PlotTransform, Points, VLine};

use articara::motion::{self, Issue, IssueKind, Series, Trajectory};
use articara::motion_export::{Feedforward, HardwareExport};
use articara::motion_run::{Criteria, PlanSnapshot, RunRecord, RunSummary};
use misarta::trajectory::InterpolationKind;

use super::ArticaraApp;
use super::file_dialog::{FileDialog, FileDialogMode, FileDialogResult};

/// Which signal the plot shows.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(super) enum PlotSignal {
    Position,
    Velocity,
    Torque,
}

impl PlotSignal {
    fn label(self) -> &'static str {
        match self {
            PlotSignal::Position => "Position",
            PlotSignal::Velocity => "Velocity",
            PlotSignal::Torque => "Torque",
        }
    }
}

/// How the robot is held in a MuJoCo run.
#[derive(Clone, Copy, PartialEq, Eq)]
#[cfg_attr(not(feature = "mujoco"), allow(dead_code))]
enum RunBase {
    /// Free base standing on a ground plane (enabled for the run).
    Ground,
    /// Base welded in place — a hanging test for limb motions.
    Fixed,
}

/// Which result the issue list shows.
#[derive(Clone, Copy, PartialEq, Eq)]
enum ResultTab {
    Plan,
    Runs,
}

/// A MuJoCo run being captured. Times are plan time (sim time minus the
/// settle period), so they line up with the timeline.
#[cfg(feature = "mujoco")]
struct Recording {
    sequence: String,
    plan: PlanSnapshot,
    source: String,
    settle: f64,
    /// Sim time at which recording stops.
    end: f64,
    last_sim_time: f64,
    times: Vec<f64>,
    q: Vec<Vec<f64>>,
    qd: Vec<Vec<f64>>,
    tau: Vec<Vec<f64>>,
    base_z: Vec<f64>,
    tilt: Vec<f64>,
}

/// A kept run and what the editor derived from it.
struct RunEntry {
    id: usize,
    record: RunRecord,
    summary: RunSummary,
    /// Fingerprint of the plan it ran (to flag runs of an older plan).
    plan_fp: Option<String>,
    overlay: bool,
}

/// How the joints' motors are simulated in MuJoCo runs and sweeps.
#[cfg(feature = "mujoco")]
#[derive(Clone, Copy, PartialEq, Eq)]
enum MotorChoice {
    /// The live sim's own controller, flat torque limit, no delay.
    Builtin,
    /// Position servo with the PD on board (Dynamixel-style).
    Servo,
    /// Torque-mode motor, PD on the host (delay inside the loop).
    HostPd,
}

#[cfg(feature = "mujoco")]
impl MotorChoice {
    fn label(self) -> &'static str {
        match self {
            MotorChoice::Builtin => "Motors: built-in",
            MotorChoice::Servo => "Motors: servo (PD in motor)",
            MotorChoice::HostPd => "Motors: PD on host",
        }
    }
}

/// Values of the robustness sweep, as typed (comma-separated lists).
#[cfg(feature = "mujoco")]
struct SweepForm {
    /// Motor-model axes (used only with a motor model selected).
    latency_ms: String,
    no_load: String,
    joint_friction_pct: String,
    friction: String,
    kp: String,
    kv: String,
    damping: String,
    effort: String,
    push: String,
    /// Push direction in the world frame.
    push_dir: [f64; 3],
    push_at: f64,
}

#[cfg(feature = "mujoco")]
impl Default for SweepForm {
    fn default() -> Self {
        Self {
            latency_ms: "10, 20".into(),
            no_load: "0.8, 1.5".into(),
            joint_friction_pct: "10".into(),
            friction: "0.4, 1.0".into(),
            kp: "0.7, 1.4".into(),
            kv: "0.5, 2.0".into(),
            damping: "0, 3".into(),
            effort: "0.8, 0.9".into(),
            push: "20, 40".into(),
            push_dir: [1.0, 0.0, 0.0],
            push_at: 0.3,
        }
    }
}

#[cfg(feature = "mujoco")]
impl SweepForm {
    /// Sweep axes; `motor` = the motor model runs use (`None` = built-in,
    /// which has no motor axes to vary).
    fn axes(&self, motor: Option<&articara::motion_sim::MotorModel>) -> Result<Vec<articara::motion_sim::SweepAxis>, String> {
        use articara::motion_sim::SweepAxis;
        let list = |name: &str, text: &str| -> Result<Vec<f64>, String> {
            text.split(',')
                .map(str::trim)
                .filter(|t| !t.is_empty())
                .map(|t| t.parse::<f64>().map_err(|_| format!("{name}: '{t}' is not a number")))
                .collect()
        };
        let mut motor_axes = Vec::new();
        if let Some(m) = motor {
            let ms: Vec<f64> = list("latency", &self.latency_ms)?.into_iter().map(|v| v / 1e3).collect();
            motor_axes.push(if m.pd_on_motor { SweepAxis::ServoLatency(ms) } else { SweepAxis::Latency(ms) });
            motor_axes.push(SweepAxis::NoLoadSpeed(list("no-load", &self.no_load)?));
            let pct: Vec<f64> = list("joint friction", &self.joint_friction_pct)?.into_iter().map(|v| v / 100.0).collect();
            motor_axes.push(SweepAxis::JointFriction(pct));
        }
        let mut axes = vec![
            SweepAxis::GroundFriction(list("friction", &self.friction)?),
            SweepAxis::KpScale(list("kp", &self.kp)?),
            SweepAxis::KvScale(list("kv", &self.kv)?),
            SweepAxis::DampingScale(list("damping", &self.damping)?),
            SweepAxis::EffortScale(list("effort", &self.effort)?),
            SweepAxis::Push { magnitudes: list("push", &self.push)?, direction: self.push_dir, at: self.push_at, duration: 0.1 },
        ];
        axes.extend(motor_axes);
        Ok(axes)
    }
}

/// A sweep running on a worker thread; results arrive one by one.
#[cfg(feature = "mujoco")]
struct SweepJob {
    rx: std::sync::mpsc::Receiver<Result<RunRecord, String>>,
    /// A single "Run in MuJoCo" with a motor model, not a sweep.
    single: bool,
    total: usize,
    received: usize,
    /// Run ids of this sweep, to report on when it's done.
    ids: Vec<usize>,
}

/// Feedforward choice in the export window.
#[derive(Clone, Copy, PartialEq, Eq)]
enum FfChoice {
    None,
    Plan,
    /// A kept run's recorded torque (by run id).
    Run(usize),
}

/// Stable text fingerprint of a plan snapshot.
fn plan_fingerprint(plan: &PlanSnapshot) -> String {
    let mut poses: Vec<_> = plan.poses.iter().map(|p| format!("{}={:?}", p.name, p.angles)).collect();
    poses.sort();
    format!("{:?}|{poses:?}|{:?}", plan.sequence.steps, plan.start)
}

/// Overlay line styles, one per run so overlaid runs stay distinguishable.
fn run_style(i: usize) -> LineStyle {
    match i % 4 {
        0 => LineStyle::dashed_dense(),
        1 => LineStyle::dotted_dense(),
        2 => LineStyle::dashed_loose(),
        _ => LineStyle::dotted_loose(),
    }
}

/// Recording continues this long after the sequence ends (s), to catch
/// overshoot and falls.
#[cfg(feature = "mujoco")]
const RUN_TAIL: f64 = 0.5;

/// Analysis of the edited sequence, recomputed only when its inputs change.
struct Analysis {
    key: u64,
    trajectory: Result<Trajectory, String>,
    series: Option<Series>,
    issues: Vec<Issue>,
}

pub(super) struct MotionEditorState {
    pub open: bool,
    /// Index into `model.sequences`.
    pub sequence: Option<usize>,
    /// Configuration the sequence starts from (full joint vector).
    start_q: Option<Vec<f64>>,
    time: f64,
    playing: bool,
    looping: bool,
    speed: f32,
    selected_key: Option<usize>,
    /// Keyframe being dragged on the timeline.
    dragging_key: Option<usize>,
    /// `(keyframe, joint)` whose value is being dragged on the plot.
    dragging_value: Option<(usize, usize)>,
    /// Last frame's plot transform: hit-tests the keyframe handles before
    /// the plot decides whether a drag pans it.
    plot_transform: Option<PlotTransform>,
    signal: PlotSignal,
    /// Joint indices shown in the plot.
    shown_joints: std::collections::BTreeSet<usize>,
    new_key_kind: InterpolationKind,
    export_open: bool,
    export: HardwareExport,
    export_ff: FfChoice,
    dlg_save_csv: FileDialog,
    analysis: Option<Analysis>,
    /// MuJoCo owns the joint positions this frame (preview must not write).
    sim_active: bool,
    /// Hold time before the sequence starts in a MuJoCo run (s).
    #[cfg_attr(not(feature = "mujoco"), allow(dead_code))]
    settle: f64,
    #[cfg_attr(not(feature = "mujoco"), allow(dead_code))]
    run_requested: bool,
    #[cfg_attr(not(feature = "mujoco"), allow(dead_code))]
    run_base: RunBase,
    #[cfg(feature = "mujoco")]
    motor_choice: MotorChoice,
    /// Motor-model values for `Servo` / `HostPd` (`pd_on_motor` follows
    /// the choice).
    #[cfg(feature = "mujoco")]
    motor: articara::motion_sim::MotorModel,
    /// Scrubbing shows the selected run's recorded joints instead of the
    /// plan.
    preview_run: bool,
    #[cfg(feature = "mujoco")]
    recording: Option<Recording>,
    runs: Vec<RunEntry>,
    next_run_id: usize,
    /// Run whose details show in the result panel.
    selected_run: Option<usize>,
    /// Shared file dialog for runs: `Some(id)` saves that run, `None` loads.
    dlg_run: FileDialog,
    run_dialog_save: Option<usize>,
    tab: ResultTab,
    /// Pass / fail thresholds for the ✔ / ✖ column.
    criteria: Criteria,
    #[cfg(feature = "mujoco")]
    sweep_open: bool,
    #[cfg(feature = "mujoco")]
    sweep_form: SweepForm,
    #[cfg(feature = "mujoco")]
    sweep_requested: bool,
    #[cfg(feature = "mujoco")]
    sweep_job: Option<SweepJob>,
}

impl Default for MotionEditorState {
    fn default() -> Self {
        Self {
            open: false,
            sequence: None,
            start_q: None,
            time: 0.0,
            playing: false,
            looping: false,
            speed: 1.0,
            selected_key: None,
            dragging_key: None,
            dragging_value: None,
            plot_transform: None,
            signal: PlotSignal::Position,
            shown_joints: Default::default(),
            new_key_kind: InterpolationKind::QuinticSmooth,
            export_open: false,
            export: HardwareExport::default(),
            export_ff: FfChoice::None,
            dlg_save_csv: FileDialog::new("dlg_save_motion_csv"),
            analysis: None,
            sim_active: false,
            settle: 1.0,
            run_requested: false,
            run_base: RunBase::Ground,
            #[cfg(feature = "mujoco")]
            motor_choice: MotorChoice::Builtin,
            #[cfg(feature = "mujoco")]
            motor: articara::motion_sim::MotorModel::typical_servo(),
            preview_run: false,
            #[cfg(feature = "mujoco")]
            recording: None,
            runs: Vec::new(),
            next_run_id: 1,
            selected_run: None,
            dlg_run: FileDialog::new("dlg_motion_run"),
            run_dialog_save: None,
            tab: ResultTab::Plan,
            criteria: Criteria::default(),
            #[cfg(feature = "mujoco")]
            sweep_open: false,
            #[cfg(feature = "mujoco")]
            sweep_form: SweepForm::default(),
            #[cfg(feature = "mujoco")]
            sweep_requested: false,
            #[cfg(feature = "mujoco")]
            sweep_job: None,
        }
    }
}

impl MotionEditorState {
    /// The motor model runs use, from the toolbar choice.
    #[cfg(feature = "mujoco")]
    fn motor_model(&self) -> Option<articara::motion_sim::MotorModel> {
        match self.motor_choice {
            MotorChoice::Builtin => None,
            MotorChoice::Servo => Some(articara::motion_sim::MotorModel { pd_on_motor: true, ..self.motor.clone() }),
            MotorChoice::HostPd => Some(articara::motion_sim::MotorModel { pd_on_motor: false, ..self.motor.clone() }),
        }
    }

    /// Conditions of a run / sweep nominal from the toolbar.
    #[cfg(feature = "mujoco")]
    fn run_conditions(&self) -> articara::motion_sim::RunConditions {
        use articara::motion_sim::{RunConditions, Support};
        RunConditions {
            support: match self.run_base {
                RunBase::Ground => Support::Ground,
                RunBase::Fixed => Support::Fixed,
            },
            settle: self.settle,
            motor: self.motor_model(),
            ..Default::default()
        }
    }

    /// Keep `record`, summarised against the plan it ran (its snapshot) or,
    /// lacking one, the plan currently open.
    fn add_run(&mut self, model: &articara::robot::RobotModel, record: RunRecord) -> &RunEntry {
        let plan = match &record.plan {
            Some(snapshot) => snapshot.trajectory(model).ok(),
            None => self.sequence.and_then(|i| model.sequences.get(i)).and_then(|seq| {
                let start = self.start_q.as_deref().unwrap_or(&model.joint_positions);
                Trajectory::from_sequence(model, seq, start).ok()
            }),
        };
        let summary = RunSummary::new(model, &record, plan.as_ref());
        let id = self.next_run_id;
        self.next_run_id += 1;
        self.selected_run = Some(id);
        self.runs.push(RunEntry {
            id,
            plan_fp: record.plan.as_ref().map(plan_fingerprint),
            record,
            summary,
            overlay: true,
        });
        self.runs.last().expect("just pushed")
    }
}

/// Sampling step of the analysis (s).
const ANALYSIS_DT: f64 = 0.01;
/// Keyframe times snap to this grid (s).
const TIME_SNAP: f64 = 0.01;

fn snap(t: f64) -> f64 {
    (t / TIME_SNAP).round() * TIME_SNAP
}

/// Fingerprint of everything the analysis depends on.
fn analysis_key(model: &articara::robot::RobotModel, seq: usize, start_q: &[f64]) -> u64 {
    let mut h = std::collections::hash_map::DefaultHasher::new();
    let s = &model.sequences[seq];
    format!("{s:?}").hash(&mut h);
    for step in &s.steps {
        if let Some(p) = model.poses.iter().find(|p| p.name == step.pose_name) {
            format!("{:?}", p.angles).hash(&mut h);
        }
    }
    start_q.iter().for_each(|q| q.to_bits().hash(&mut h));
    for j in &model.joints {
        (j.lower.to_bits(), j.upper.to_bits(), j.velocity.to_bits(), j.effort.to_bits()).hash(&mut h);
    }
    h.finish()
}

/// A keyframe's value on a position curve in the plot.
#[derive(Clone, Copy)]
struct KeyHandle {
    key: usize,
    joint: usize,
    /// Index into the shown joints (for the curve colour).
    color_index: usize,
    t: f64,
    /// Plotted value (° for rotations, m for slides).
    y: f64,
    /// Plotted units per model unit.
    scale: f64,
}

fn issue_color(kind: IssueKind) -> egui::Color32 {
    match kind {
        IssueKind::Position => egui::Color32::from_rgb(230, 70, 70),
        IssueKind::Velocity => egui::Color32::from_rgb(240, 160, 40),
        IssueKind::Torque => egui::Color32::from_rgb(200, 90, 230),
        IssueKind::Collision => egui::Color32::from_rgb(90, 170, 240),
    }
}

fn series_color(i: usize) -> egui::Color32 {
    const PALETTE: [egui::Color32; 6] = [
        egui::Color32::from_rgb(90, 160, 255),
        egui::Color32::from_rgb(110, 210, 120),
        egui::Color32::from_rgb(255, 200, 80),
        egui::Color32::from_rgb(240, 120, 200),
        egui::Color32::from_rgb(120, 220, 220),
        egui::Color32::from_rgb(200, 160, 255),
    ];
    PALETTE[i % PALETTE.len()]
}

impl ArticaraApp {
    /// Open the motion editor on sequence `seq`.
    pub(super) fn open_motion_editor(&mut self, seq: usize) {
        let m = &mut self.motion;
        m.open = true;
        if m.sequence != Some(seq) {
            m.sequence = Some(seq);
            m.start_q = None;
            m.time = 0.0;
            m.selected_key = None;
            m.analysis = None;
        }
    }

    /// Docked bottom panel; call between the status bar and the side panels.
    pub(super) fn draw_motion_editor(&mut self, ui: &mut egui::Ui) {
        if !self.motion.open {
            return;
        }
        let Some(mut model) = self.model.take() else {
            self.motion.open = false;
            return;
        };
        #[cfg(feature = "mujoco")]
        {
            self.motion.sim_active = self.sim.mujoco_sim.is_some();
        }
        let mut edit: Option<String> = None;
        egui::Panel::bottom("motion_editor_panel")
            .default_size(300.0)
            .size_range(160.0..=700.0)
            .resizable(true)
            .show_inside(ui, |ui| {
                edit = self.motion_editor_contents(ui, &mut model);
            });
        self.motion_export_window(ui.ctx(), &model);
        self.motion_csv_dialog(ui.ctx(), &model);
        self.motion_run_dialog(ui.ctx(), &model);
        self.model = Some(model);
        if let Some(desc) = edit {
            self.mark_edit(&desc);
        }
        #[cfg(feature = "mujoco")]
        {
            if std::mem::take(&mut self.motion.run_requested) {
                self.motion_run_in_mujoco();
            }
            if self.motion.recording.is_some() {
                self.motion_record_run();
                ui.ctx().request_repaint();
            }
            self.motion_sweep_window(ui.ctx());
            if std::mem::take(&mut self.motion.sweep_requested) {
                self.motion_start_sweep();
            }
            if self.motion.sweep_job.is_some() {
                self.motion_poll_sweep();
                ui.ctx().request_repaint_after(std::time::Duration::from_millis(100));
            }
        }
    }

    /// Restart MuJoCo at the editor's start pose and play the sequence
    /// after the settle time, recording from scratch.
    #[cfg(feature = "mujoco")]
    fn motion_run_in_mujoco(&mut self) {
        let Some(seq_idx) = self.motion.sequence else { return };
        if self.motion.motor_choice != MotorChoice::Builtin {
            // The motor model needs its own control loop: run headless on
            // a worker thread; the result lands in the Runs table.
            let Some(model) = self.model.as_ref() else { return };
            let Some(seq) = model.sequences.get(seq_idx).cloned() else { return };
            let start_q = self.motion.start_q.clone().unwrap_or_else(|| model.joint_positions.clone());
            let cond = self.motion.run_conditions();
            let name = format!("run {}", self.motion.next_run_id);
            let model = model.clone();
            let (tx, rx) = std::sync::mpsc::channel();
            std::thread::spawn(move || {
                let _ = tx.send(articara::motion_sim::simulate(&model, &seq, &start_q, &cond, name));
            });
            self.motion.sweep_job = Some(SweepJob { rx, single: true, total: 1, received: 0, ids: Vec::new() });
            self.motion.playing = false;
            self.motion.tab = ResultTab::Runs;
            self.status_message = format!("MuJoCo: running '{}' with {} (headless)…", self.model.as_ref().map_or("", |m| &m.sequences[seq_idx].name), self.motion.run_conditions().label());
            return;
        }
        self.stop_dynamics_sim();
        let Some(model) = self.model.as_mut() else { return };
        let start_q = self.motion.start_q.clone().unwrap_or_else(|| model.joint_positions.clone());
        model.joint_positions = start_q.clone();
        let seq = model.sequences[seq_idx].clone();
        let (anim, duration) = match (
            motion::keyframe_animation(model, &seq, &start_q, self.motion.settle),
            Trajectory::from_sequence(model, &seq, &start_q),
        ) {
            (Ok(a), Ok(t)) => (a, t.duration()),
            (Err(e), _) | (_, Err(e)) => {
                self.status_message = format!("Run in MuJoCo: {e}");
                return;
            }
        };
        let plan = PlanSnapshot::capture(model, &seq, &start_q);
        // The run's conditions come from the editor, not from whatever the
        // viewport happens to show; the user's base lock is restored once
        // the sim is built.
        let saved_lock = self.sim.mujoco_base_locked;
        match self.motion.run_base {
            RunBase::Ground => {
                if !self.view.show_ground_plane {
                    self.view.show_ground_plane = true;
                    // Turned back off when the sim stops.
                    self.view.ground_plane_auto = true;
                }
            }
            RunBase::Fixed => self.sim.mujoco_base_locked = [true; 6],
        }
        self.start_mujoco_sim();
        self.sim.mujoco_base_locked = saved_lock;
        let Some(sim) = self.sim.mujoco_sim.as_mut() else { return };
        let end = self.motion.settle + duration + RUN_TAIL;
        sim.set_trace_max((end / sim.timestep().max(1e-5)) as usize + 1000);
        sim.start_sequence(anim, seq.name.clone());
        self.sim.dynamics_sim_paused = false;
        self.motion.playing = false;
        self.motion.tab = ResultTab::Runs;
        let base = match self.motion.run_base {
            RunBase::Ground => "on ground",
            RunBase::Fixed => "fixed base",
        };
        self.motion.recording = Some(Recording {
            sequence: seq.name.clone(),
            plan,
            source: format!("MuJoCo, {base}, settle {:.2} s", self.motion.settle),
            settle: self.motion.settle,
            end,
            last_sim_time: f64::NEG_INFINITY,
            times: Vec::new(),
            q: Vec::new(),
            qd: Vec::new(),
            tau: Vec::new(),
            base_z: Vec::new(),
            tilt: Vec::new(),
        });
        self.status_message = format!("MuJoCo: running '{}' after {:.1} s settle", seq.name, self.motion.settle);
    }

    /// Pull new trace frames of the active run; finish it once the sequence
    /// (plus a short tail) has played or the sim was stopped.
    #[cfg(feature = "mujoco")]
    fn motion_record_run(&mut self) {
        let Some(rec) = self.motion.recording.as_mut() else { return };
        let finished = match self.sim.mujoco_sim.as_ref() {
            None => true,
            Some(sim) => {
                let since = rec.last_sim_time;
                for f in sim.trace().filter(|f| f.time > since) {
                    rec.last_sim_time = f.time;
                    let t = f.time - rec.settle;
                    // Before the sequence starts the robot is only settling.
                    if t < 0.0 {
                        continue;
                    }
                    rec.times.push(t);
                    rec.q.push(f.q.clone());
                    rec.qd.push(f.qvel.clone());
                    rec.tau.push(f.tau.clone());
                    rec.base_z.push(f.base_pos.map_or(f64::NAN, |p| p[2]));
                    rec.tilt.push(f.base_quat.map_or(f64::NAN, |[_, x, y, _]| (1.0 - 2.0 * (x * x + y * y)).clamp(-1.0, 1.0).acos()));
                }
                // Follow the sim on the timeline.
                self.motion.time = (rec.last_sim_time - rec.settle).max(0.0);
                rec.last_sim_time >= rec.end
            }
        };
        if !finished {
            return;
        }
        self.sim.dynamics_sim_paused = true;
        let Some(rec) = self.motion.recording.take() else { return };
        let Some(model) = self.model.as_ref() else { return };
        if rec.times.is_empty() {
            self.status_message = "MuJoCo run stopped before the sequence started".into();
            return;
        }
        let id = self.motion.next_run_id;
        let record = RunRecord::from_rows(
            model,
            format!("run {id}"),
            rec.sequence,
            rec.source,
            rec.times,
            &rec.q,
            Some(&rec.qd),
            Some(&rec.tau),
            Some(rec.base_z),
            Some(rec.tilt),
            Some(rec.plan),
        );
        let entry = self.motion.add_run(model, record);
        self.status_message = format!(
            "MuJoCo {} done: {} issue(s), max tracking error {:.1}°, max tilt {:.0}°",
            entry.record.name,
            entry.summary.issues.len(),
            entry.summary.tracking.first().map_or(0.0, |t| t.1.to_degrees()),
            entry.summary.max_tilt.unwrap_or(0.0).to_degrees()
        );
    }

    #[cfg(feature = "mujoco")]
    fn motion_sweep_window(&mut self, ctx: &egui::Context) {
        let st = &mut self.motion;
        if !st.sweep_open {
            return;
        }
        let mut open = true;
        egui::Window::new("🧪 Robustness sweep").open(&mut open).resizable(false).show(ctx, |ui| {
            ui.label(
                egui::RichText::new(
                    "Runs the sequence headless under nominal conditions, then with each value below \
                     changed alone (motor torque limits enforced). Results go to the Runs table.",
                )
                .small(),
            );
            let f = &mut st.sweep_form;
            egui::Grid::new("sweep_form").num_columns(2).show(ui, |ui| {
                for (label, text, tip) in [
                    ("ground μ", &mut f.friction, "Sliding friction (nominal 0.7)"),
                    ("kp ×", &mut f.kp, "Scale on every joint's position gain"),
                    ("kv ×", &mut f.kv, "Scale on every joint's velocity gain"),
                    ("damping ×", &mut f.damping, "Scale on passive joint damping"),
                    ("effort ×", &mut f.effort, "Scale on motor torque limits (weak / hot motors)"),
                    ("push [N]", &mut f.push, "Push on the root link for 0.1 s"),
                    ("delay [ms]", &mut f.latency_ms, "Loop delay (motor model only)"),
                    ("τ=0 @ ×v", &mut f.no_load, "No-load speed × velocity limit (motor model only)"),
                    ("joint fric [%]", &mut f.joint_friction_pct, "Joint friction, % of stall torque (motor model only)"),
                ] {
                    ui.label(label).on_hover_text(tip);
                    ui.text_edit_singleline(text);
                    ui.end_row();
                }
                ui.label("push dir / at");
                ui.horizontal(|ui| {
                    for (name, dir) in [("+X", [1.0, 0.0, 0.0]), ("−X", [-1.0, 0.0, 0.0]), ("+Y", [0.0, 1.0, 0.0]), ("−Y", [0.0, -1.0, 0.0])] {
                        ui.selectable_value(&mut f.push_dir, dir, name);
                    }
                    ui.add(egui::DragValue::new(&mut f.push_at).range(0.0..=60.0).speed(0.01).suffix(" s"));
                });
                ui.end_row();
            });
            ui.separator();
            ui.horizontal(|ui| {
                ui.label("Pass if tilt ≤");
                let mut tilt = st.criteria.max_tilt.to_degrees();
                if ui.add(egui::DragValue::new(&mut tilt).range(1.0..=90.0).suffix("°")).changed() {
                    st.criteria.max_tilt = tilt.to_radians();
                }
                ui.label("and tracking ≤");
                let mut track = st.criteria.max_tracking.to_degrees();
                if ui.add(egui::DragValue::new(&mut track).range(0.1..=90.0).speed(0.1).suffix("°")).changed() {
                    st.criteria.max_tracking = track.to_radians();
                }
                ui.label("and no limit issues during the motion");
            });
            let motor = st.motor_model();
            ui.label(
                egui::RichText::new(match &motor {
                    Some(_) => "Nominal uses the toolbar's motor model; the delay / τ=0 / joint-friction rows vary it.",
                    None => "Built-in motors: the delay / τ=0 / joint-friction rows are ignored (pick a motor model in the toolbar).",
                })
                .small()
                .weak(),
            );
            match st.sweep_form.axes(motor.as_ref()) {
                Ok(axes) => {
                    let n = articara::motion_sim::one_at_a_time(&st.run_conditions(), &axes).len();
                    match &st.sweep_job {
                        Some(job) => {
                            ui.add(egui::ProgressBar::new(job.received as f32 / job.total.max(1) as f32).text(format!("{}/{}", job.received, job.total)));
                        }
                        None => {
                            if ui.button(format!("▶ Run {n} conditions")).clicked() {
                                st.sweep_requested = true;
                            }
                        }
                    }
                }
                Err(e) => {
                    ui.colored_label(egui::Color32::LIGHT_RED, e);
                }
            }
        });
        st.sweep_open &= open;
    }

    #[cfg(feature = "mujoco")]
    fn motion_start_sweep(&mut self) {
        use articara::motion_sim::{RunConditions, one_at_a_time, simulate};
        let (Some(model), Some(seq_idx)) = (self.model.as_ref(), self.motion.sequence) else { return };
        let Some(seq) = model.sequences.get(seq_idx).cloned() else { return };
        let axes = match self.motion.sweep_form.axes(self.motion.motor_model().as_ref()) {
            Ok(a) => a,
            Err(e) => {
                self.status_message = format!("Sweep: {e}");
                return;
            }
        };
        let nominal: RunConditions = self.motion.run_conditions();
        let conds = one_at_a_time(&nominal, &axes);
        let start_q = self.motion.start_q.clone().unwrap_or_else(|| model.joint_positions.clone());
        let model = model.clone();
        let (tx, rx) = std::sync::mpsc::channel();
        let total = conds.len();
        let prefix = nominal.label();
        std::thread::spawn(move || {
            for cond in conds {
                // Name by what differs from nominal.
                let label = cond.label();
                let name = label.strip_prefix(&prefix).map(|r| r.trim_start_matches(", ").to_string()).unwrap_or(label);
                let name = if name.is_empty() { "nominal".to_string() } else { name };
                if tx.send(simulate(&model, &seq, &start_q, &cond, name)).is_err() {
                    return;
                }
            }
        });
        self.motion.sweep_job = Some(SweepJob { rx, single: false, total, received: 0, ids: Vec::new() });
        self.motion.tab = ResultTab::Runs;
        self.status_message = format!("Sweep: running {total} conditions…");
    }

    #[cfg(feature = "mujoco")]
    fn motion_poll_sweep(&mut self) {
        let Some(model) = self.model.as_ref() else { return };
        let st = &mut self.motion;
        let Some(job) = st.sweep_job.as_mut() else { return };
        let single = job.single;
        let mut results = Vec::new();
        while let Ok(r) = job.rx.try_recv() {
            results.push(r);
        }
        job.received += results.len();
        let mut errors = Vec::new();
        let mut new_ids = Vec::new();
        for r in results {
            match r {
                Ok(record) => {
                    let id = st.add_run(model, record).id;
                    if let Some(e) = st.runs.iter_mut().find(|e| e.id == id) {
                        // Many runs: keep the plot readable.
                        e.overlay = single;
                    }
                    new_ids.push(id);
                }
                Err(e) => errors.push(e),
            }
        }
        let Some(job) = st.sweep_job.as_mut() else { return };
        job.ids.extend(new_ids);
        if !errors.is_empty() {
            self.status_message = format!("Sweep: {}", errors.join("; "));
        }
        if job.received >= job.total {
            let job = st.sweep_job.take().expect("checked above");
            let fails: Vec<String> = st
                .runs
                .iter()
                .filter(|r| job.ids.contains(&r.id))
                .filter(|r| !r.summary.verdict(&st.criteria).is_empty())
                .map(|r| r.record.name.clone())
                .collect();
            self.status_message = if single {
                match st.runs.iter().find(|r| job.ids.contains(&r.id)) {
                    Some(run) => format!(
                        "MuJoCo {} done: {} issue(s), max tracking error {:.1}°, max tilt {:.0}°",
                        run.record.name,
                        run.summary.issues.len(),
                        run.summary.tracking.first().map_or(0.0, |t| t.1.to_degrees()),
                        run.summary.max_tilt.unwrap_or(0.0).to_degrees()
                    ),
                    None => self.status_message.clone(),
                }
            } else if fails.is_empty() {
                format!("Sweep: all {} conditions pass", job.ids.len())
            } else {
                format!("Sweep: {}/{} pass — fails: {}", job.ids.len() - fails.len(), job.ids.len(), fails.join(", "))
            };
        }
    }

    /// Load / save run CSVs.
    fn motion_run_dialog(&mut self, ctx: &egui::Context, model: &articara::robot::RobotModel) {
        let FileDialogResult::Confirmed(path) = self.motion.dlg_run.show(ctx) else { return };
        let st = &mut self.motion;
        self.status_message = match st.run_dialog_save.take() {
            Some(id) => match st.runs.iter().find(|r| r.id == id) {
                Some(run) => match std::fs::write(&path, run.record.to_csv()) {
                    Ok(()) => format!("Saved {} → {}", run.record.name, path.display()),
                    Err(e) => format!("Save run: {e}"),
                },
                None => "Save run: the run is gone".into(),
            },
            None => match std::fs::read_to_string(&path).map_err(|e| e.to_string()).and_then(|t| RunRecord::from_csv(&t)) {
                Ok(mut record) => {
                    if record.name == "imported" {
                        record.name = path.file_stem().map_or("imported".into(), |s| s.to_string_lossy().into_owned());
                    }
                    // A log without a sequence name belongs to the open one.
                    if record.sequence.is_empty() {
                        if let Some(seq) = st.sequence.and_then(|i| model.sequences.get(i)) {
                            record.sequence = seq.name.clone();
                        }
                    }
                    let missing = record.joints.iter().filter(|j| !model.joint_map.contains_key(j.as_str())).count();
                    st.tab = ResultTab::Runs;
                    let entry = st.add_run(model, record);
                    format!(
                        "Loaded {} ({} samples){}",
                        entry.record.name,
                        entry.record.times.len(),
                        if missing > 0 { format!(" — {missing} column(s) match no joint") } else { String::new() }
                    )
                }
                Err(e) => format!("Load run: {e}"),
            },
        };
    }

    fn motion_editor_contents(
        &mut self,
        ui: &mut egui::Ui,
        model: &mut articara::robot::RobotModel,
    ) -> Option<String> {
        let mut edit = None;
        let st = &mut self.motion;

        // ── Sequence picker ──
        if st.sequence.is_some_and(|i| i >= model.sequences.len()) {
            st.sequence = None;
        }
        ui.horizontal(|ui| {
            ui.strong("🎞 Motion Editor");
            let current = st.sequence.map(|i| model.sequences[i].name.clone()).unwrap_or_else(|| "(choose)".into());
            egui::ComboBox::from_id_salt("motion_seq").selected_text(current).show_ui(ui, |ui| {
                for (i, s) in model.sequences.iter().enumerate() {
                    if ui.selectable_label(st.sequence == Some(i), &s.name).clicked() && st.sequence != Some(i) {
                        st.sequence = Some(i);
                        st.start_q = None;
                        st.time = 0.0;
                        st.selected_key = None;
                    }
                }
            });
            if ui.button("➕ New").on_hover_text("New empty sequence").clicked() {
                let mut n = model.sequences.len();
                let name = loop {
                    let name = format!("motion_{n}");
                    if !model.sequences.iter().any(|s| s.name == name) {
                        break name;
                    }
                    n += 1;
                };
                model.sequences.push(articara::robot::Sequence { name: name.clone(), steps: Vec::new() });
                st.sequence = Some(model.sequences.len() - 1);
                st.start_q = None;
                st.time = 0.0;
                edit = Some(format!("Create sequence '{name}'"));
            }
            #[cfg(feature = "mujoco")]
            {
                ui.separator();
                let recording = st.recording.is_some() || st.sweep_job.is_some();
                let has_steps = st.sequence.and_then(|i| model.sequences.get(i)).is_some_and(|s| !s.steps.is_empty());
                if ui
                    .add_enabled(!recording && has_steps, egui::Button::new("🦾 Run in MuJoCo"))
                    .on_hover_text("Restart MuJoCo at the start pose, hold it for the settle time, play this sequence and record q / q̇ / τ to compare with the plan")
                    .clicked()
                {
                    st.run_requested = true;
                }
                egui::ComboBox::from_id_salt("motion_run_base")
                    .selected_text(match st.run_base {
                        RunBase::Ground => "On ground",
                        RunBase::Fixed => "Fixed base",
                    })
                    .show_ui(ui, |ui| {
                        ui.selectable_value(&mut st.run_base, RunBase::Ground, "On ground")
                            .on_hover_text("Free base standing on a ground plane");
                        ui.selectable_value(&mut st.run_base, RunBase::Fixed, "Fixed base")
                            .on_hover_text("Base held in place: a hanging test for limb motions");
                    });
                ui.add(egui::DragValue::new(&mut st.settle).range(0.0..=5.0).speed(0.05).prefix("settle ").suffix(" s"))
                    .on_hover_text("Hold the start pose this long before the sequence starts (lets a legged robot land)");
                egui::ComboBox::from_id_salt("motion_motor")
                    .selected_text(st.motor_choice.label())
                    .show_ui(ui, |ui| {
                        for (c, tip) in [
                            (MotorChoice::Builtin, "The live sim's controller: flat torque limit, no delay. Runs animate in the viewport."),
                            (MotorChoice::Servo, "Position servo running its own PD (Dynamixel-style): the delay only postpones targets. Runs headless."),
                            (MotorChoice::HostPd, "Torque-mode motor with the PD on the host: the delay sits inside the feedback loop. Runs headless."),
                        ] {
                            ui.selectable_value(&mut st.motor_choice, c, c.label()).on_hover_text(tip);
                        }
                    });
                if st.motor_choice != MotorChoice::Builtin {
                    let m = &mut st.motor;
                    let mut ms = m.latency * 1e3;
                    if ui.add(egui::DragValue::new(&mut ms).range(0.0..=100.0).speed(0.5).suffix(" ms")).on_hover_text("Loop delay").changed() {
                        m.latency = ms / 1e3;
                    }
                    let mut no_load = m.no_load_speed.unwrap_or(0.0);
                    if ui
                        .add(egui::DragValue::new(&mut no_load).range(0.0..=5.0).speed(0.02).prefix("τ=0 @").suffix("×v"))
                        .on_hover_text("Speed at which a motor's torque falls to 0, × the joint's velocity limit (0 = flat torque limit)")
                        .changed()
                    {
                        m.no_load_speed = (no_load > 0.0).then_some(no_load);
                    }
                    let mut pct = m.friction * 100.0;
                    if ui.add(egui::DragValue::new(&mut pct).range(0.0..=50.0).speed(0.5).prefix("fric ").suffix(" %")).on_hover_text("Joint friction, % of stall torque").changed() {
                        m.friction = pct / 100.0;
                    }
                }
                if recording || st.sweep_job.as_ref().is_some_and(|j| j.single) {
                    ui.spinner();
                }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.button("✖").on_hover_text("Close the motion editor").clicked() {
                    st.open = false;
                    st.playing = false;
                }
            });
        });
        let Some(seq_idx) = st.sequence else {
            ui.label("Choose or create a sequence to edit it on a timeline.");
            return edit;
        };

        // The start configuration is captured once per sequence so the
        // timeline is deterministic while the preview moves the model.
        if st.start_q.as_ref().is_none_or(|q| q.len() != model.joint_positions.len()) {
            st.start_q = Some(model.joint_positions.clone());
        }
        let start_q = st.start_q.clone().unwrap_or_default();

        // ── Analysis (cached) ──
        let key = analysis_key(model, seq_idx, &start_q);
        if st.analysis.as_ref().is_none_or(|a| a.key != key) {
            let trajectory = Trajectory::from_sequence(model, &model.sequences[seq_idx], &start_q);
            let series = trajectory.as_ref().ok().map(|t| motion::sample_series(model, t, ANALYSIS_DT));
            let issues = series.as_ref().map(|s| motion::check(model, s)).unwrap_or_default();
            if st.shown_joints.is_empty() || st.shown_joints.iter().any(|&j| j >= model.joints.len()) {
                // Default view: joints with problems, else the moving ones.
                st.shown_joints = issues.iter().map(|i| i.joint).collect();
                if st.shown_joints.is_empty() {
                    if let Some(s) = &series {
                        st.shown_joints = s
                            .joints
                            .iter()
                            .zip(&s.q)
                            .filter(|(_, q)| q.iter().any(|v| (v - q[0]).abs() > 1e-6))
                            .map(|(j, _)| *j)
                            .take(4)
                            .collect();
                    }
                }
            }
            st.analysis = Some(Analysis { key, trajectory, series, issues });
        }
        let analysis = st.analysis.as_ref().expect("analysis computed above");
        let (duration, key_times) = match &analysis.trajectory {
            Ok(t) => (t.duration(), t.keyframe_times()),
            Err(e) => {
                ui.colored_label(egui::Color32::LIGHT_RED, format!("⚠ {e}"));
                return edit;
            }
        };

        // ── Transport + key operations ──
        let mut seek: Option<f64> = None;
        ui.horizontal(|ui| {
            if ui.button(if st.playing { "⏸" } else { "▶" }).on_hover_text("Play / pause (kinematic preview)").clicked() {
                if !st.playing && st.time >= duration {
                    st.time = 0.0;
                }
                st.playing = !st.playing;
            }
            if ui.button("⏮").on_hover_text("Back to start").clicked() {
                st.playing = false;
                seek = Some(0.0);
            }
            ui.checkbox(&mut st.looping, "Loop");
            ui.add(egui::DragValue::new(&mut st.speed).range(0.1..=4.0).speed(0.05).suffix("×"));
            ui.label(format!("{:.2} / {:.2} s", st.time, duration));
            ui.separator();

            if ui
                .button("◆ Key at playhead")
                .on_hover_text("Add a keyframe at the playhead holding the current posture (pose it with the sliders or IK first)")
                .clicked()
            {
                st.playing = false;
                let angles = motion::movable_joints(model)
                    .into_iter()
                    .map(|ji| (model.joints[ji].name.clone(), model.joint_positions[ji]))
                    .collect();
                let t = snap(st.time);
                let k = motion::insert_keyframe(model, seq_idx, t, angles, st.new_key_kind);
                st.selected_key = Some(k);
                edit = Some("Add keyframe".into());
            }
            egui::ComboBox::from_id_salt("motion_new_kind")
                .selected_text(st.new_key_kind.label())
                .show_ui(ui, |ui| {
                    for k in InterpolationKind::ALL {
                        ui.selectable_value(&mut st.new_key_kind, k, k.label());
                    }
                })
                .response
                .on_hover_text("Curve for new keys");

            if let Some(k) = st.selected_key.filter(|&k| k < key_times.len()) {
                ui.separator();
                ui.label(format!("Key {k} @ {:.2} s", key_times[k]));
                if ui
                    .button("⟲ Capture")
                    .on_hover_text("Replace this key's pose with the current posture (affects every sequence using that pose)")
                    .clicked()
                {
                    let pose_name = model.sequences[seq_idx].steps[k].pose_name.clone();
                    let angles = motion::movable_joints(model)
                        .into_iter()
                        .map(|ji| (model.joints[ji].name.clone(), model.joint_positions[ji]))
                        .collect();
                    if let Some(p) = model.poses.iter_mut().find(|p| p.name == pose_name) {
                        p.angles = angles;
                        edit = Some(format!("Capture pose '{pose_name}'"));
                    }
                }
                let step = &mut model.sequences[seq_idx].steps[k];
                let mut kind = step.kind;
                egui::ComboBox::from_id_salt("motion_key_kind")
                    .selected_text(kind.label())
                    .show_ui(ui, |ui| {
                        for kk in InterpolationKind::ALL {
                            ui.selectable_value(&mut kind, kk, kk.label());
                        }
                    })
                    .response
                    .on_hover_text("Curve into this key");
                if kind != step.kind {
                    step.kind = kind;
                    edit = Some("Change keyframe curve".into());
                }
                if ui.button("🗑").on_hover_text("Delete this key (its pose is kept)").clicked() {
                    motion::delete_keyframe(&mut model.sequences[seq_idx], k);
                    st.selected_key = None;
                    edit = Some("Delete keyframe".into());
                }
            }

            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui
                    .button("📤 Export…")
                    .on_hover_text("Export the trajectory for a real controller: its rate, target velocities, torque feedforward, hold times")
                    .clicked()
                {
                    st.export_open = true;
                }
                if ui.button("Start = current").on_hover_text("Use the current posture as the sequence's starting point").clicked() {
                    st.playing = false;
                    st.start_q = Some(model.joint_positions.clone());
                }
            });
        });

        // ── Timeline strip ──
        let (rect, response) =
            ui.allocate_exact_size(egui::vec2(ui.available_width(), 34.0), egui::Sense::click_and_drag());
        let span = duration.max(1.0) * 1.05;
        let x_of = |t: f64| rect.left() + 8.0 + (t / span) as f32 * (rect.width() - 16.0);
        let t_of = |x: f32| (((x - rect.left() - 8.0) / (rect.width() - 16.0)) as f64 * span).max(0.0);
        let painter = ui.painter_at(rect);
        painter.rect_filled(rect, 3.0, ui.visuals().extreme_bg_color);
        let mid = rect.center().y;
        painter.line_segment(
            [egui::pos2(x_of(0.0), mid), egui::pos2(x_of(duration), mid)],
            egui::Stroke::new(2.0_f32, ui.visuals().weak_text_color()),
        );
        for issue in &analysis.issues {
            let (x0, x1) = (x_of(issue.t_start), x_of(issue.t_end).max(x_of(issue.t_start) + 2.0));
            painter.rect_filled(
                egui::Rect::from_min_max(egui::pos2(x0, rect.bottom() - 6.0), egui::pos2(x1, rect.bottom() - 2.0)),
                1.0,
                issue_color(issue.kind),
            );
        }
        let seq_name = model.sequences[seq_idx].name.clone();
        let current_fp = plan_fingerprint(&PlanSnapshot::capture(model, &model.sequences[seq_idx], &start_q));
        let mut run_action: Option<RunAction> = None;
        let selected = st
            .selected_run
            .and_then(|id| st.runs.iter().find(|r| r.id == id))
            .filter(|r| r.record.sequence == seq_name);
        if let Some(run) = selected {
            for issue in &run.summary.issues {
                let (x0, x1) = (x_of(issue.t_start), x_of(issue.t_end).max(x_of(issue.t_start) + 2.0));
                painter.rect_filled(
                    egui::Rect::from_min_max(egui::pos2(x0, rect.bottom() - 12.0), egui::pos2(x1, rect.bottom() - 8.0)),
                    1.0,
                    issue_color(issue.kind).gamma_multiply(0.6),
                );
            }
        }
        let mut tick = 0.0;
        while tick <= span {
            let x = x_of(tick);
            painter.line_segment([egui::pos2(x, rect.top() + 2.0), egui::pos2(x, rect.top() + 7.0)], egui::Stroke::new(1.0_f32, ui.visuals().weak_text_color()));
            painter.text(egui::pos2(x + 2.0, rect.top() + 1.0), egui::Align2::LEFT_TOP, format!("{tick:.0}"), egui::FontId::monospace(9.0), ui.visuals().weak_text_color());
            tick += if span > 20.0 { 5.0 } else { 1.0 };
        }
        for (k, &t) in key_times.iter().enumerate() {
            let c = egui::pos2(x_of(t), mid);
            let r = if st.selected_key == Some(k) { 7.0 } else { 5.0 };
            let fill = if st.selected_key == Some(k) { egui::Color32::from_rgb(255, 210, 80) } else { egui::Color32::from_rgb(200, 200, 210) };
            painter.add(egui::Shape::convex_polygon(
                vec![c + egui::vec2(0.0, -r), c + egui::vec2(r, 0.0), c + egui::vec2(0.0, r), c + egui::vec2(-r, 0.0)],
                fill,
                egui::Stroke::new(1.0_f32, egui::Color32::BLACK),
            ));
        }
        let px = x_of(st.time);
        painter.line_segment([egui::pos2(px, rect.top()), egui::pos2(px, rect.bottom())], egui::Stroke::new(2.0_f32, egui::Color32::from_rgb(255, 90, 90)));

        let near_key = |pos: egui::Pos2| {
            key_times
                .iter()
                .enumerate()
                .map(|(k, &t)| (k, (x_of(t) - pos.x).abs()))
                .filter(|(_, d)| *d < 8.0)
                .min_by(|a, b| a.1.total_cmp(&b.1))
                .map(|(k, _)| k)
        };
        if response.drag_started() {
            // A drag only registers after the pointer has moved, so hit-test
            // where the press began, not where the pointer is now.
            let origin = ui.input(|i| i.pointer.press_origin()).or(response.interact_pointer_pos());
            st.dragging_key = origin.and_then(near_key);
            if let Some(k) = st.dragging_key {
                st.selected_key = Some(k);
                st.playing = false;
            }
        }
        if let Some(pos) = response.interact_pointer_pos() {
            if response.dragged() {
                match st.dragging_key {
                    Some(k) => {
                        let t = motion::move_keyframe(&mut model.sequences[seq_idx], k, snap(t_of(pos.x)));
                        seek = Some(t);
                        edit = Some("Move keyframe".into());
                    }
                    None => {
                        st.playing = false;
                        seek = Some(t_of(pos.x).min(duration));
                    }
                }
            } else if response.clicked() {
                st.playing = false;
                st.selected_key = near_key(pos);
                seek = Some(match st.selected_key {
                    Some(k) => key_times[k],
                    None => t_of(pos.x).min(duration),
                });
            }
        }
        if response.drag_stopped() {
            st.dragging_key = None;
        }

        // ── Plot + side lists ──
        let series = analysis.series.as_ref();
        ui.horizontal_top(|ui| {
            // Joint list.
            ui.vertical(|ui| {
                ui.set_width(170.0);
                ui.horizontal(|ui| {
                    for s in [PlotSignal::Position, PlotSignal::Velocity, PlotSignal::Torque] {
                        ui.selectable_value(&mut st.signal, s, s.label());
                    }
                });
                egui::ScrollArea::vertical().id_salt("motion_joints").max_height(ui.available_height()).show(ui, |ui| {
                    for ji in motion::movable_joints(model) {
                        let n_issues = analysis.issues.iter().filter(|i| i.joint == ji).count();
                        let mut on = st.shown_joints.contains(&ji);
                        let label = if n_issues > 0 { format!("⚠ {}", model.joints[ji].name) } else { model.joints[ji].name.clone() };
                        if ui.checkbox(&mut on, label).changed() {
                            if on {
                                st.shown_joints.insert(ji);
                            } else {
                                st.shown_joints.remove(&ji);
                            }
                        }
                    }
                });
            });
            ui.separator();

            // Results on the right; the plot takes what's left.
            let plot_width = (ui.available_width() - 470.0).max(200.0);
            ui.vertical(|ui| {
                ui.set_width(plot_width);
                if let Some(series) = series {
                    // Keyframe handles on the position curves: drag one up or
                    // down to change that joint's angle in the key's pose.
                    let handles: Vec<KeyHandle> = match (&analysis.trajectory, st.signal) {
                        (Ok(traj), PlotSignal::Position) => {
                            let joints = &model.joints;
                            key_times
                                .iter()
                                .enumerate()
                                .flat_map(|(k, &t)| {
                                    let q = traj.sample(t).0;
                                    st.shown_joints.iter().enumerate().filter_map(move |(n, &ji)| {
                                        let scale = if joints[ji].joint_type != "prismatic" { 180.0 / std::f64::consts::PI } else { 1.0 };
                                        q.get(ji).map(|v| KeyHandle { key: k, joint: ji, color_index: n, t, y: v * scale, scale })
                                    })
                                })
                                .collect()
                        }
                        _ => Vec::new(),
                    };
                    let hit = |tf: &PlotTransform, pos: egui::Pos2| {
                        handles
                            .iter()
                            .map(|h| (h, tf.position_from_point(&egui_plot::PlotPoint::new(h.t, h.y)).distance(pos)))
                            .filter(|(_, d)| *d < 8.0)
                            .min_by(|a, b| a.1.total_cmp(&b.1))
                            .map(|(h, _)| *h)
                    };
                    let pointer = ui.input(|i| i.pointer.hover_pos());
                    let on_handle = st.dragging_value.is_some()
                        || st.plot_transform.as_ref().zip(pointer).is_some_and(|(tf, p)| hit(tf, p).is_some());
                    let plot = Plot::new("motion_plot")
                        .height(ui.available_height().max(80.0))
                        .allow_scroll(false)
                        .allow_drag(!on_handle)
                        .x_axis_label("t [s]")
                        .legend(egui_plot::Legend::default());
                    let resp = plot.show(ui, |plot_ui| {
                        for (n, &ji) in st.shown_joints.iter().enumerate() {
                            let Some(c) = series.joints.iter().position(|&j| j == ji) else { continue };
                            let joint = &model.joints[ji];
                            let revolute = joint.joint_type != "prismatic";
                            // Show angles in degrees; slides stay in m.
                            let scale = if revolute && st.signal != PlotSignal::Torque { 180.0 / std::f64::consts::PI } else { 1.0 };
                            let data = match st.signal {
                                PlotSignal::Position => &series.q[c],
                                PlotSignal::Velocity => &series.qd[c],
                                PlotSignal::Torque => &series.tau[c],
                            };
                            let color = series_color(n);
                            let pts: PlotPoints = series.times.iter().zip(data).map(|(t, v)| [*t, v * scale]).collect();
                            plot_ui.line(Line::new(joint.name.clone(), pts).color(color).width(1.5_f32));
                            let bounds: Vec<f64> = match st.signal {
                                PlotSignal::Position if joint.joint_type != "continuous" && joint.upper > joint.lower => vec![joint.lower, joint.upper],
                                PlotSignal::Velocity if joint.velocity > 0.0 => vec![-joint.velocity, joint.velocity],
                                PlotSignal::Torque if joint.effort > 0.0 => vec![-joint.effort, joint.effort],
                                _ => vec![],
                            };
                            for b in bounds {
                                plot_ui.hline(HLine::new("", b * scale).color(color.gamma_multiply(0.6)).style(LineStyle::dashed_loose()));
                            }
                            let overlaid = st.runs.iter().filter(|r| r.overlay && r.record.sequence == seq_name);
                            for (ri, run) in overlaid.enumerate() {
                                let rec = &run.record;
                                let Some(c) = rec.column(&joint.name) else { continue };
                                let col = match st.signal {
                                    PlotSignal::Position => Some(&rec.q[c]),
                                    PlotSignal::Velocity => rec.qd.as_ref().map(|v| &v[c]),
                                    PlotSignal::Torque => rec.tau.as_ref().map(|v| &v[c]),
                                };
                                let Some(col) = col else { continue };
                                // Thin out dense traces for drawing.
                                let stride = (col.len() / 2000).max(1);
                                let pts: PlotPoints =
                                    rec.times.iter().zip(col).step_by(stride).map(|(t, v)| [*t, v * scale]).collect();
                                plot_ui.line(
                                    Line::new(format!("{} ({})", joint.name, rec.name), pts)
                                        .color(color)
                                        .width(1.0_f32)
                                        .style(run_style(ri)),
                                );
                            }
                        }
                        plot_ui.vline(VLine::new("", st.time).color(egui::Color32::from_rgb(255, 90, 90)));
                        for &t in &key_times {
                            plot_ui.vline(VLine::new("", t).color(egui::Color32::from_gray(110)).style(LineStyle::dotted_dense()));
                        }
                        for h in &handles {
                            let active = st.dragging_value == Some((h.key, h.joint));
                            let selected = st.selected_key == Some(h.key);
                            plot_ui.points(
                                Points::new("", vec![[h.t, h.y]])
                                    .shape(MarkerShape::Diamond)
                                    .radius(if active || selected { 5.5_f32 } else { 4.0_f32 })
                                    .color(if active { egui::Color32::from_rgb(255, 210, 80) } else { series_color(h.color_index) })
                                    .filled(true),
                            );
                        }
                        plot_ui.pointer_coordinate()
                    });
                    st.plot_transform = Some(resp.transform);
                    let r = &resp.response;
                    if r.drag_started() {
                        let origin = ui.input(|i| i.pointer.press_origin());
                        if let Some(h) = origin.and_then(|p| hit(&resp.transform, p)) {
                            st.dragging_value = Some((h.key, h.joint));
                            st.selected_key = Some(h.key);
                            st.playing = false;
                            seek = Some(h.t);
                        }
                    }
                    if let (Some((k, ji)), Some(pos)) = (st.dragging_value, r.interact_pointer_pos()) {
                        if r.dragged() {
                            if let Some(h) = handles.iter().find(|h| h.key == k && h.joint == ji) {
                                let joint = &model.joints[ji];
                                let mut v = resp.transform.value_from_position(pos).y / h.scale;
                                if joint.joint_type != "continuous" && joint.upper > joint.lower {
                                    v = v.clamp(joint.lower, joint.upper);
                                }
                                let pose_name = model.sequences[seq_idx].steps[k].pose_name.clone();
                                let joint_name = joint.name.clone();
                                if let Some(p) = model.poses.iter_mut().find(|p| p.name == pose_name) {
                                    p.angles.insert(joint_name.clone(), v);
                                    // One undo entry per drag (same description).
                                    edit = Some(format!("Drag '{pose_name}' {joint_name}"));
                                }
                                seek = Some(h.t);
                            }
                        }
                    }
                    if r.drag_stopped() {
                        st.dragging_value = None;
                    }
                    if let Some(h) = pointer.filter(|_| r.hovered()).and_then(|p| hit(&resp.transform, p)) {
                        let shared = model.sequences.iter().flat_map(|s| &s.steps).filter(|s| s.pose_name == model.sequences[seq_idx].steps[h.key].pose_name).count();
                        r.clone().on_hover_text(format!(
                            "Key {} · {} = {:.2}{}\nDrag up/down to change it{}",
                            h.key,
                            model.joints[h.joint].name,
                            h.y,
                            if h.scale != 1.0 { "°" } else { " m" },
                            if shared > 1 { format!(" (pose used by {shared} steps: all change)") } else { String::new() }
                        ));
                    }
                    if r.clicked() {
                        if let Some(p) = resp.inner {
                            st.playing = false;
                            seek = Some(p.x.clamp(0.0, duration));
                        }
                    }
                }
            });
            ui.separator();

            ui.vertical(|ui| {
                let n_runs = st.runs.iter().filter(|r| r.record.sequence == seq_name).count();
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut st.tab, ResultTab::Plan, "Plan");
                    ui.selectable_value(&mut st.tab, ResultTab::Runs, format!("Runs ({n_runs})"));
                    #[cfg(feature = "mujoco")]
                    if ui
                        .small_button("🧪 Sweep…")
                        .on_hover_text("Run this sequence headless under varied conditions (friction, gains, motor torque, pushes)")
                        .clicked()
                    {
                        st.sweep_open = true;
                    }
                    ui.checkbox(&mut st.preview_run, "▶ show run")
                        .on_hover_text("Scrubbing / playing shows the selected run's recorded joint angles instead of the plan");
                    if ui
                        .small_button("📂 Load…")
                        .on_hover_text("Load a run CSV: a saved run, or a hardware log with a time column and one column per joint")
                        .clicked()
                    {
                        st.run_dialog_save = None;
                        st.dlg_run.open("Load run CSV", FileDialogMode::Open, None, &["csv"]);
                    }
                });
                #[cfg(feature = "mujoco")]
                if let Some(rec) = &st.recording {
                    ui.horizontal(|ui| {
                        ui.spinner();
                        ui.label(format!("Recording… {:.2} s", rec.times.last().copied().unwrap_or(0.0)));
                    });
                }
                let mut clicked: Option<&Issue> = None;
                match st.tab {
                    ResultTab::Plan => {
                        clicked = issue_list(
                            ui,
                            model,
                            &analysis.issues,
                            &|_| false,
                            "Torques are fixed-base inverse dynamics: exact for arms and legs in the air, not for legs carrying the body.",
                        );
                    }
                    ResultTab::Runs if n_runs == 0 => {
                        ui.label("No runs yet: Run in MuJoCo, or load a CSV.");
                    }
                    ResultTab::Runs => {
                        run_action = runs_table(ui, model, &st.runs, &seq_name, st.selected_run, &current_fp, &st.criteria);
                        if let Some(run) = selected {
                            ui.separator();
                            ui.label(egui::RichText::new(format!("{} — {}", run.record.name, run.record.source)).small().weak());
                            if run.plan_fp.as_ref().is_some_and(|fp| *fp != current_fp) {
                                ui.colored_label(egui::Color32::YELLOW, "⟳ ran an older plan")
                                    .on_hover_text("The plan has been edited since this run. Run again to compare, or ⟲ to restore that plan.");
                            }
                            let s = &run.summary;
                            if let Some(tilt) = s.max_tilt.map(f64::to_degrees) {
                                let color = if tilt > 45.0 { egui::Color32::LIGHT_RED } else { ui.visuals().text_color() };
                                let z = s.min_base_z.map_or(String::new(), |z| format!(", min z {z:.3} m"));
                                ui.colored_label(color, format!("base: max tilt {tilt:.0}°{z}"))
                                    .on_hover_text("Root link orientation and height over the run; a tilt past ~45° usually means it fell.");
                            }
                            if let Some(&(ji, err, t)) = s.tracking.first() {
                                ui.label(format!("max tracking error: {} {:.1}° @ {t:.2}s", model.joints[ji].name, err.to_degrees()))
                                    .on_hover_text(
                                        s.tracking
                                            .iter()
                                            .take(8)
                                            .map(|&(j, e, t)| format!("{}: {:.2}° @ {t:.2}s", model.joints[j].name, e.to_degrees()))
                                            .collect::<Vec<_>>()
                                            .join("\n"),
                                    );
                            }
                            clicked = issue_list(
                                ui,
                                model,
                                &s.issues,
                                &|i| s.after_end(i),
                                "Checked on the recorded signals (MuJoCo: applied torques, contact included). Entries after the motion ends (settling, landing) are marked.",
                            );
                        }
                    }
                }
                if let Some(issue) = clicked {
                    st.playing = false;
                    seek = Some(issue.t_start.min(duration));
                    st.shown_joints.insert(issue.joint);
                }
            });
        });

        match run_action {
            Some(RunAction::Select(id)) => st.selected_run = Some(id),
            Some(RunAction::Overlay(id, on)) => {
                if let Some(r) = st.runs.iter_mut().find(|r| r.id == id) {
                    r.overlay = on;
                }
            }
            Some(RunAction::Save(id)) => {
                let name = st.runs.iter().find(|r| r.id == id).map(|r| r.record.name.replace(' ', "_")).unwrap_or_default();
                st.run_dialog_save = Some(id);
                st.dlg_run.open(&format!("Save {name}.csv"), FileDialogMode::Save, None, &["csv"]);
            }
            Some(RunAction::Delete(id)) => {
                st.runs.retain(|r| r.id != id);
                if st.selected_run == Some(id) {
                    st.selected_run = None;
                }
            }
            Some(RunAction::Restore(id)) => {
                if let Some(plan) = st.runs.iter().find(|r| r.id == id).and_then(|r| r.record.plan.clone()) {
                    let (idx, start) = plan.restore(model);
                    st.sequence = Some(idx);
                    st.start_q = Some(start);
                    st.selected_key = None;
                    st.playing = false;
                    edit = Some(format!("Restore plan of '{}'", plan.sequence.name));
                }
            }
            None => {}
        }

        // ── Playback / preview ──
        if st.playing {
            let dt = ui.input(|i| i.stable_dt).min(0.1) as f64 * st.speed as f64;
            let mut t = st.time + dt;
            if t >= duration {
                if st.looping && duration > 0.0 {
                    t %= duration;
                } else {
                    t = duration;
                    st.playing = false;
                }
            }
            seek = Some(t);
            ui.ctx().request_repaint();
        }
        if let (Some(t), Ok(traj)) = (seek, &analysis.trajectory) {
            st.time = t.clamp(0.0, duration);
            // While MuJoCo runs, it owns the joints; only the playhead moves.
            if !st.sim_active {
                let run = st
                    .selected_run
                    .filter(|_| st.preview_run)
                    .and_then(|id| st.runs.iter().find(|r| r.id == id))
                    .filter(|r| r.record.sequence == model.sequences[seq_idx].name);
                model.joint_positions = traj.sample(st.time).0;
                if let Some(run) = run {
                    // The run's recorded angles at this time, by joint name.
                    let rec = &run.record;
                    let k = rec.times.partition_point(|&x| x <= st.time).saturating_sub(1);
                    for (ji, j) in model.joints.iter().enumerate() {
                        if let Some(v) = rec.column(&j.name).map(|c| rec.q[c][k]).filter(|v| v.is_finite()) {
                            model.joint_positions[ji] = v;
                        }
                    }
                } else {
                    model.enforce_mimic();
                }
            }
        }
        edit
    }

    /// Export window: controller rate, holds, velocity / feedforward
    /// columns, and the plan's open problems before anything is written.
    fn motion_export_window(&mut self, ctx: &egui::Context, model: &articara::robot::RobotModel) {
        let st = &mut self.motion;
        if !st.export_open {
            return;
        }
        let Some(seq_name) = st.sequence.and_then(|i| model.sequences.get(i)).map(|s| s.name.clone()) else {
            st.export_open = false;
            return;
        };
        let mut open = true;
        egui::Window::new("📤 Export for hardware").open(&mut open).resizable(false).show(ctx, |ui| {
            let e = &mut st.export;
            egui::Grid::new("export_form").num_columns(2).show(ui, |ui| {
                ui.label("rate");
                ui.add(egui::DragValue::new(&mut e.rate_hz).range(1.0..=10000.0).speed(10.0).suffix(" Hz"))
                    .on_hover_text("The controller's update rate: one row per control period");
                ui.end_row();
                ui.label("hold before / after");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut e.hold_before).range(0.0..=10.0).speed(0.05).suffix(" s"));
                    ui.add(egui::DragValue::new(&mut e.hold_after).range(0.0..=10.0).speed(0.05).suffix(" s"));
                })
                .response
                .on_hover_text("Hold the start pose before the motion and the end pose after it");
                ui.end_row();
                ui.label("columns");
                ui.checkbox(&mut e.velocity, "target velocity (qd)");
                ui.end_row();
                ui.label("torque feedforward");
                let runs: Vec<(usize, String)> = st
                    .runs
                    .iter()
                    .filter(|r| r.record.sequence == seq_name && r.record.tau.is_some())
                    .map(|r| (r.id, r.record.name.clone()))
                    .collect();
                if let FfChoice::Run(id) = st.export_ff {
                    if !runs.iter().any(|(rid, _)| *rid == id) {
                        st.export_ff = FfChoice::None;
                    }
                }
                let label = match st.export_ff {
                    FfChoice::None => "none (position only)".to_string(),
                    FfChoice::Plan => "plan inverse dynamics".to_string(),
                    FfChoice::Run(id) => format!("recorded: {}", runs.iter().find(|r| r.0 == id).map_or("?", |r| r.1.as_str())),
                };
                egui::ComboBox::from_id_salt("export_ff").selected_text(label).show_ui(ui, |ui| {
                    ui.selectable_value(&mut st.export_ff, FfChoice::None, "none (position only)");
                    ui.selectable_value(&mut st.export_ff, FfChoice::Plan, "plan inverse dynamics")
                        .on_hover_text("Fixed-base τ = M·q̈ + h: right for arms and legs in the air, not for legs carrying the body");
                    for (id, name) in &runs {
                        ui.selectable_value(&mut st.export_ff, FfChoice::Run(*id), format!("recorded: {name}"))
                            .on_hover_text("Torques that run applied (MuJoCo on the ground: contacts included)");
                    }
                });
                ui.end_row();
            });

            // What should give pause before this goes to a robot.
            let plan_issues = st.analysis.as_ref().map_or(0, |a| a.issues.len());
            if plan_issues > 0 {
                ui.colored_label(egui::Color32::LIGHT_RED, format!("⚠ the plan has {plan_issues} limit issue(s) — see the Plan tab"));
            }
            if let FfChoice::Run(id) = st.export_ff {
                if let Some(run) = st.runs.iter().find(|r| r.id == id) {
                    let why = run.summary.verdict(&st.criteria);
                    if !why.is_empty() {
                        ui.colored_label(egui::Color32::LIGHT_RED, format!("⚠ {} fails: {}", run.record.name, why.join("; ")));
                    }
                    if run.plan_fp.as_deref().is_some_and(|fp| {
                        st.sequence
                            .and_then(|i| model.sequences.get(i))
                            .is_some_and(|seq| fp != plan_fingerprint(&PlanSnapshot::capture(model, seq, st.start_q.as_deref().unwrap_or(&model.joint_positions))))
                    }) {
                        ui.colored_label(egui::Color32::YELLOW, format!("⟳ {} ran an older plan: its torques may not fit this one", run.record.name));
                    }
                }
            }
            if st.export_ff == FfChoice::Plan && st.run_base == RunBase::Ground {
                ui.colored_label(egui::Color32::YELLOW, "Plan feedforward ignores ground contact; for a standing robot prefer a recorded MuJoCo run.");
            }
            let rows = ((st.export.hold_before + st.export.hold_after + st.analysis.as_ref().and_then(|a| a.trajectory.as_ref().ok()).map_or(0.0, |t| t.duration()))
                * st.export.rate_hz)
                .round() as usize
                + 1;
            if ui.button(format!("💾 Save CSV ({rows} rows)…")).clicked() {
                st.dlg_save_csv.open("Export for hardware", FileDialogMode::Save, None, &["csv"]);
            }
        });
        st.export_open &= open;
    }

    fn motion_csv_dialog(&mut self, ctx: &egui::Context, model: &articara::robot::RobotModel) {
        if let FileDialogResult::Confirmed(path) = self.motion.dlg_save_csv.show(ctx) {
            let st = &self.motion;
            let seq = st.sequence.and_then(|i| model.sequences.get(i));
            let result = match (st.analysis.as_ref().map(|a| &a.trajectory), seq) {
                (Some(Ok(traj)), Some(seq)) => {
                    let ff = match st.export_ff {
                        FfChoice::None => Feedforward::None,
                        FfChoice::Plan => Feedforward::PlanInverseDynamics,
                        FfChoice::Run(id) => st.runs.iter().find(|r| r.id == id).map_or(Feedforward::None, |r| Feedforward::Recorded(&r.record)),
                    };
                    let csv = articara::motion_export::hardware_csv(model, &seq.name, traj, &st.export, ff);
                    let rows = csv.lines().filter(|l| !l.starts_with('#')).count().saturating_sub(1);
                    std::fs::write(&path, csv).map(|_| rows).map_err(|e| e.to_string())
                }
                _ => Err("no valid trajectory".to_string()),
            };
            self.status_message = match result {
                Ok(rows) => format!("Exported {rows} rows → {}", path.display()),
                Err(e) => format!("Export error: {e}"),
            };
        }
    }
}

/// Issue list with a summary line; returns the issue the user clicked.
fn issue_list<'a>(
    ui: &mut egui::Ui,
    model: &articara::robot::RobotModel,
    issues: &'a [Issue],
    after_end: &dyn Fn(&Issue) -> bool,
    note: &str,
) -> Option<&'a Issue> {
    if issues.is_empty() {
        ui.colored_label(egui::Color32::from_rgb(110, 210, 120), "✔ Within limits")
            .on_hover_text(format!("Joint range, declared velocity and declared effort are respected everywhere. {note}"));
    } else {
        ui.colored_label(egui::Color32::LIGHT_RED, format!("⚠ {} issue(s)", issues.len())).on_hover_text(note);
    }
    let mut clicked = None;
    egui::ScrollArea::vertical().id_salt("motion_issues").show(ui, |ui| {
        for issue in issues {
            let joint = &model.joints[issue.joint];
            let late = after_end(issue);
            let late_note = if late { " (after end)" } else { "" };
            let text = if issue.kind == IssueKind::Collision {
                format!(
                    "{:.2}–{:.2}s {} {}{late_note}",
                    issue.t_start,
                    issue.t_end,
                    issue.detail.as_deref().unwrap_or(&joint.name),
                    issue.kind.label(),
                )
            } else {
                let deg = joint.joint_type != "prismatic" && issue.kind != IssueKind::Torque;
                let (unit, f) = match (issue.kind, deg) {
                    (IssueKind::Torque, _) => (if joint.joint_type == "prismatic" { "N" } else { "N·m" }, 1.0),
                    (IssueKind::Velocity, true) => ("°/s", 180.0 / std::f64::consts::PI),
                    (IssueKind::Position, true) => ("°", 180.0 / std::f64::consts::PI),
                    (IssueKind::Velocity, false) => ("m/s", 1.0),
                    (IssueKind::Position, false) | (IssueKind::Collision, _) => ("m", 1.0),
                };
                format!(
                    "{:.2}–{:.2}s {} {}: {:.1} (limit {:.1}) {unit}{late_note}",
                    issue.t_start,
                    issue.t_end,
                    joint.name,
                    issue.kind.label(),
                    issue.peak * f,
                    issue.limit * f,
                )
            };
            let color = if late { issue_color(issue.kind).gamma_multiply(0.5) } else { issue_color(issue.kind) };
            if ui.add(egui::Label::new(egui::RichText::new(text).small().color(color)).sense(egui::Sense::click())).clicked() {
                clicked = Some(issue);
            }
        }
    });
    clicked
}

/// What the user did in the runs table (applied after the layout pass).
enum RunAction {
    Select(usize),
    Overlay(usize, bool),
    Save(usize),
    Delete(usize),
    Restore(usize),
}

/// Side-by-side numbers of the sequence's runs. Ratios are peak / declared
/// limit (red above 1); "—" where the run didn't record that signal.
fn runs_table(
    ui: &mut egui::Ui,
    model: &articara::robot::RobotModel,
    runs: &[RunEntry],
    sequence: &str,
    selected: Option<usize>,
    current_fp: &str,
    criteria: &Criteria,
) -> Option<RunAction> {
    let mut action = None;
    // Peak during the motion; ⚑ when something after it peaked higher.
    let ratio = |ui: &mut egui::Ui, v: Option<(usize, f64)>, after: Option<(usize, f64)>| {
        ui.horizontal(|ui| {
            ui.spacing_mut().item_spacing.x = 2.0;
            match v {
                Some((ji, r)) => {
                    // Exactly at the limit = clamped there: the motor saturated.
                    let saturated = (r - 1.0).abs() < 1e-3;
                    let (color, note) = if saturated {
                        (egui::Color32::from_rgb(240, 160, 40), " — at the limit: motor saturated")
                    } else if r > 1.0 {
                        (egui::Color32::LIGHT_RED, "")
                    } else {
                        (ui.visuals().text_color(), "")
                    };
                    ui.colored_label(color, format!("{r:.2}")).on_hover_text(format!("{} (during the motion){note}", model.joints[ji].name));
                }
                None => {
                    ui.weak("—");
                }
            }
            if let Some((ji, ra)) = after.filter(|(_, ra)| *ra > v.map_or(0.0, |(_, r)| r) && *ra > 1.0) {
                ui.colored_label(egui::Color32::from_rgb(200, 150, 90), "⚑")
                    .on_hover_text(format!("After the motion ended (settling / landing): {} {ra:.2}", model.joints[ji].name));
            }
        });
    };
    egui::ScrollArea::vertical().id_salt("motion_runs").max_height(150.0).show(ui, |ui| {
        egui::Grid::new("motion_runs_grid").striped(true).spacing([6.0, 2.0]).show(ui, |ui| {
            for (h, tip) in [
                ("", ""),
                ("", "Pass / fail against the sweep criteria (tilt, tracking, limit issues during the motion)"),
                ("run", ""),
                ("issues", "During the motion (+ after it ended)"),
                ("τ/max", "Peak |torque| ÷ declared effort during the motion"),
                ("vel/max", "Peak |velocity| ÷ declared velocity during the motion"),
                ("sat s", "Seconds some motor is at ≥ 95 % of its torque (whole run: motion, landing, settling)"),
                ("track°", "Largest |q − plan|"),
                ("tilt°", "Largest base tilt"),
                ("", ""),
            ] {
                let r = ui.label(egui::RichText::new(h).small().strong());
                if !tip.is_empty() {
                    r.on_hover_text(tip);
                }
            }
            ui.end_row();
            for run in runs.iter().filter(|r| r.record.sequence == sequence) {
                let mut on = run.overlay;
                if ui.checkbox(&mut on, "").on_hover_text("Overlay on the plot").changed() {
                    action = Some(RunAction::Overlay(run.id, on));
                }
                let why = run.summary.verdict(criteria);
                if why.is_empty() {
                    ui.colored_label(egui::Color32::from_rgb(110, 210, 120), "✔").on_hover_text("Passes");
                } else {
                    ui.colored_label(egui::Color32::LIGHT_RED, "✖").on_hover_text(why.join("\n"));
                }
                let stale = run.plan_fp.as_deref().is_some_and(|fp| fp != current_fp);
                let label = format!("{}{}", run.record.name, if stale { " ⟳" } else { "" });
                if ui
                    .selectable_label(selected == Some(run.id), label)
                    .on_hover_text(format!("{}{}", run.record.source, if stale { "\n⟳ ran an older plan" } else { "" }))
                    .clicked()
                {
                    action = Some(RunAction::Select(run.id));
                }
                let n = run.summary.issues_during();
                let late = run.summary.issues.len() - n;
                ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = 2.0;
                    if n > 0 {
                        ui.colored_label(egui::Color32::LIGHT_RED, n.to_string());
                    } else {
                        ui.colored_label(egui::Color32::from_rgb(110, 210, 120), "0");
                    }
                    if late > 0 {
                        ui.weak(format!("+{late}")).on_hover_text(format!("{late} more after the motion ended (settling / landing)"));
                    }
                });
                ratio(ui, run.summary.worst_torque, run.summary.worst_torque_after);
                ratio(ui, run.summary.worst_velocity, run.summary.worst_velocity_after);
                match run.summary.saturated_time {
                    Some(t) => {
                        let color = if t >= 0.1 { egui::Color32::from_rgb(240, 160, 40) } else { ui.visuals().text_color() };
                        ui.colored_label(color, format!("{t:.2}"));
                    }
                    None => {
                        ui.weak("—");
                    }
                }
                match run.summary.tracking.first() {
                    Some(&(ji, e, _)) => {
                        ui.label(format!("{:.1}", e.to_degrees())).on_hover_text(&model.joints[ji].name);
                    }
                    None => {
                        ui.weak("—");
                    }
                }
                match run.summary.max_tilt {
                    Some(t) => {
                        let color = if t.to_degrees() > 45.0 { egui::Color32::LIGHT_RED } else { ui.visuals().text_color() };
                        ui.colored_label(color, format!("{:.0}", t.to_degrees()));
                    }
                    None => {
                        ui.weak("—");
                    }
                }
                ui.horizontal(|ui| {
                    if run.record.plan.is_some() && ui.small_button("⟲").on_hover_text("Restore the plan this run executed (undoable)").clicked() {
                        action = Some(RunAction::Restore(run.id));
                    }
                    if ui.small_button("💾").on_hover_text("Save as CSV").clicked() {
                        action = Some(RunAction::Save(run.id));
                    }
                    if ui.small_button("🗑").on_hover_text("Forget this run").clicked() {
                        action = Some(RunAction::Delete(run.id));
                    }
                });
                ui.end_row();
            }
        });
    });
    action
}
