//! Headless MuJoCo runs of a sequence (`articara::motion_sim`).
#![cfg(feature = "mujoco")]

use std::path::PathBuf;

use articara::motion_run::RunSummary;
use articara::motion_sim::{Push, RunConditions, Support, simulate};
use articara::robot::RobotModel;

fn namiashi() -> RobotModel {
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/namiashi/namiashi.misa");
    RobotModel::from_misa(&path).unwrap()
}

fn jump(model: &RobotModel) -> articara::robot::Sequence {
    model.sequences.iter().find(|s| s.name == "jump").unwrap().clone()
}

#[test]
fn ground_run_stands_and_respects_torque_limits() {
    let model = namiashi();
    let seq = jump(&model);
    let run = simulate(&model, &seq, &model.joint_positions, &RunConditions::default(), "nominal").unwrap();

    // Plan time 0 … duration (1 s) + tail (0.5 s).
    assert!(run.times[0].abs() < 0.01);
    assert!((run.times.last().unwrap() - 1.5).abs() < 0.01, "{}", run.times.last().unwrap());
    assert_eq!(run.source, "MuJoCo, on ground");

    // Motors saturate: no joint ever exceeds its declared effort.
    let tau = run.tau.as_ref().unwrap();
    for (c, name) in run.joints.iter().enumerate() {
        let effort = model.joints[model.joint_map[name]].effort;
        if effort > 0.0 {
            let peak = tau[c].iter().fold(0.0f64, |m, v| m.max(v.abs()));
            assert!(peak <= effort * 1.001, "{name}: {peak} > {effort}");
        }
    }

    let summary = RunSummary::new(&model, &run, None);
    let tilt = summary.max_tilt.unwrap().to_degrees();
    assert!(tilt < 30.0, "fell over: tilt {tilt}°");
    assert!(summary.min_base_z.unwrap() > 0.0);
}

#[test]
fn fixed_base_does_not_move_and_push_is_reflected_in_label() {
    let model = namiashi();
    let seq = jump(&model);
    let cond = RunConditions {
        support: Support::Fixed,
        kp_scale: 0.5,
        push: Some(Push { link: None, at: 0.2, force: [30.0, 0.0, 0.0], duration: 0.1 }),
        ..Default::default()
    };
    assert_eq!(cond.label(), "MuJoCo, fixed base, kp×0.50, push 30 N @ 0.20s");
    let run = simulate(&model, &seq, &model.joint_positions, &cond, "hang").unwrap();
    let z = run.base_z.as_ref().unwrap();
    let (lo, hi) = z.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), v| (lo.min(*v), hi.max(*v)));
    assert!(hi - lo < 1e-6, "fixed base moved {lo}..{hi}");
}

#[test]
fn one_at_a_time_varies_each_axis_alone() {
    use articara::motion_sim::{SweepAxis, one_at_a_time};
    let nominal = RunConditions::default();
    let conds = one_at_a_time(
        &nominal,
        &[
            SweepAxis::GroundFriction(vec![0.4, 0.7, 1.0]),
            SweepAxis::EffortScale(vec![0.8]),
            SweepAxis::Push { magnitudes: vec![20.0], direction: [0.0, 2.0, 0.0], at: 0.3, duration: 0.1 },
        ],
    );
    let labels: Vec<_> = conds.iter().map(RunConditions::label).collect();
    // 0.7 is nominal friction, so it isn't repeated.
    assert_eq!(
        labels,
        [
            "MuJoCo, on ground",
            "MuJoCo, on ground, μ 0.40",
            "MuJoCo, on ground, μ 1.00",
            "MuJoCo, on ground, effort×0.80",
            "MuJoCo, on ground, push 20 N @ 0.30s",
        ]
    );
    assert_eq!(conds[4].push.as_ref().unwrap().force, [0.0, 20.0, 0.0]);
}

#[test]
fn weak_motors_are_caught_by_the_verdict() {
    let model = namiashi();
    let seq = jump(&model);
    let plan = articara::motion::Trajectory::from_sequence(&model, &seq, &model.joint_positions).unwrap();
    let criteria = articara::motion_run::Criteria::default();
    let verdict = |cond: RunConditions| {
        let run = simulate(&model, &seq, &model.joint_positions, &cond, "v").unwrap();
        RunSummary::new(&model, &run, Some(&plan)).verdict(&criteria)
    };
    // Motors at 30 % can't hold the crouch: tracking error blows up.
    let weak = verdict(RunConditions { effort_scale: 0.3, ..Default::default() });
    assert!(weak.iter().any(|w| w.contains("tracking")), "{weak:?}");
}

#[test]
fn export_with_recorded_feedforward_from_a_mujoco_run() {
    use articara::motion_export::{Feedforward, HardwareExport, hardware_csv};
    let model = namiashi();
    let seq = jump(&model);
    let plan = articara::motion::Trajectory::from_sequence(&model, &seq, &model.joint_positions).unwrap();
    let run = simulate(&model, &seq, &model.joint_positions, &RunConditions::default(), "sim").unwrap();
    let opts = HardwareExport { rate_hz: 500.0, hold_before: 0.5, hold_after: 0.5, velocity: true };
    let csv = hardware_csv(&model, &seq.name, &plan, &opts, Feedforward::Recorded(&run));

    let mut lines = csv.lines().filter(|l| !l.starts_with('#'));
    let header: Vec<&str> = lines.next().unwrap().split(',').collect();
    let rows: Vec<Vec<f64>> = lines.map(|l| l.split(',').map(|c| c.parse().unwrap()).collect()).collect();
    // 0.5 + 1.0 + 0.5 s at 500 Hz.
    assert_eq!(rows.len(), 1001);
    let movable = articara::motion::movable_joints(&model).len();
    assert_eq!(header.len(), 1 + 3 * movable);

    // Mid-motion feedforward equals the run's recorded torque there.
    let col = header.iter().position(|h| *h == "tau_ff:FL_calf_joint").unwrap();
    let rc = run.column("FL_calf_joint").unwrap();
    let k_run = run.times.iter().position(|&t| (t - 0.5).abs() < 1e-3).unwrap();
    let row = rows.iter().position(|r| (r[0] - 1.0).abs() < 1e-9).unwrap(); // plan t = 0.5
    let (exported, recorded) = (rows[row][col], run.tau.as_ref().unwrap()[rc][k_run]);
    assert!((exported - recorded).abs() < 0.05, "{exported} vs {recorded}");
    // Every feedforward respects the (enforced) torque limit.
    let effort = model.joints[model.joint_map["FL_calf_joint"]].effort;
    assert!(rows.iter().all(|r| r[col].abs() <= effort * 1.001));
}

/// `jump_hw` / `jump_hw_high` / `jump_hw_safe` are `jump` tuned for the real robot by
/// `examples/jump_tune.rs`, on the 3.3 kg hardware models (both mass
/// distributions) driven by typical on-board-PD servos: within every
/// joint's range and velocity in plan, and passing the criteria (tracking
/// ≤ 15° / ≤ 20° / ≤ 20°) in MuJoCo — where the original fails.
#[test]
fn jump_hw_is_feasible_on_the_real_robot_where_jump_is_not() {
    use articara::motion_run::Criteria;
    use articara::motion_sim::MotorModel;
    let servo = RunConditions { motor: Some(MotorModel::typical_servo()), ..Default::default() };
    for fixture in ["namiashi_3p3_hip.misa", "namiashi_3p3_prop.misa"] {
        let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/namiashi").join(fixture);
        let model = RobotModel::from_misa(&path).unwrap();
        let check = |name: &str, criteria: &Criteria| {
            let seq = model.sequences.iter().find(|s| s.name == name).unwrap().clone();
            let plan = articara::motion::Trajectory::from_sequence(&model, &seq, &model.joint_positions).unwrap();
            let plan_issues = articara::motion::check(&model, &articara::motion::sample_series(&model, &plan, 0.005)).len();
            let run = simulate(&model, &seq, &model.joint_positions, &servo, name).unwrap();
            let summary = RunSummary::new(&model, &run, Some(&plan));
            (plan_issues, summary.verdict(criteria), summary.saturated_time)
        };
        let strict = Criteria { max_tracking: 15f64.to_radians(), ..Criteria::default() };
        let loose = Criteria { max_tracking: 20f64.to_radians(), ..Criteria::default() };
        for (name, criteria) in [("jump_hw", &strict), ("jump_hw_high", &loose), ("jump_hw_safe", &loose)] {
            let (plan_issues, verdict, saturated) = check(name, criteria);
            assert_eq!(plan_issues, 0, "{fixture} {name}");
            assert!(verdict.is_empty(), "{fixture} {name}: {verdict:?}");
            // Soft landing (reach, absorb, slow stand-up): the motors are
            // pinned ≈ 0.1 s in all (the original `jump` ≈ 0.35 s; before
            // the landing was tuned, jump_hw_high ≈ 0.34 s after the apex alone).
            let saturated = saturated.unwrap();
            assert!(saturated < 0.2, "{fixture} {name}: saturated {saturated:.3} s");
        }
        let (plan_issues, verdict, _) = check("jump", &strict);
        assert!(plan_issues > 0 && !verdict.is_empty(), "{fixture}");
    }
}

#[test]
fn motor_model_torque_speed_line() {
    use articara::motion_sim::MotorModel;
    let m = MotorModel { no_load_speed: Some(1.0), ..MotorModel::ideal() };
    // Stall: full effort both ways.
    assert_eq!(m.torque_range(2.0, 10.0, 0.0), (-2.0, 2.0));
    // Half speed forward: half torque to keep driving, full to brake.
    assert_eq!(m.torque_range(2.0, 10.0, 5.0), (-2.0, 1.0));
    // At / past no-load speed nothing is left to drive with.
    assert_eq!(m.torque_range(2.0, 10.0, 10.0), (-2.0, 0.0));
    assert_eq!(m.torque_range(2.0, 10.0, -5.0), (-1.0, 2.0));
    assert_eq!(MotorModel::ideal().torque_range(2.0, 10.0, 5.0), (-2.0, 2.0));
}

/// The custom control loop with no effects tracks like the built-in
/// controller, and each hardware effect only makes it worse.
#[test]
fn motor_effects_degrade_tracking_from_the_ideal_loop() {
    use articara::motion_sim::MotorModel;
    let path = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("tests/fixtures/namiashi/namiashi_3p3_hip.misa");
    let model = RobotModel::from_misa(&path).unwrap();
    let seq = model.sequences.iter().find(|s| s.name == "jump_hw").unwrap().clone();
    let plan = articara::motion::Trajectory::from_sequence(&model, &seq, &model.joint_positions).unwrap();
    let track = |motor: Option<MotorModel>| {
        let cond = RunConditions { motor, ..Default::default() };
        let run = simulate(&model, &seq, &model.joint_positions, &cond, "m").unwrap();
        RunSummary::new(&model, &run, Some(&plan)).tracking[0].1.to_degrees()
    };
    let builtin = track(None);
    let ideal = track(Some(MotorModel::ideal()));
    assert!((ideal - builtin).abs() < 2.0, "ideal loop {ideal:.2}° vs built-in {builtin:.2}°");
    let late = track(Some(MotorModel { latency: 0.02, ..MotorModel::ideal() }));
    let curve = track(Some(MotorModel { no_load_speed: Some(1.0), ..MotorModel::ideal() }));
    assert!(late > ideal && curve > ideal, "ideal {ideal:.2}°, 20 ms {late:.2}°, τ–ω {curve:.2}°");
    // A delay in front of an on-servo PD only postpones the targets: far
    // milder than the same delay inside a host-side feedback loop.
    let servo = track(Some(MotorModel { latency: 0.02, pd_on_motor: true, ..MotorModel::ideal() }));
    assert!(servo < late, "servo-side 20 ms {servo:.2}° vs host-side {late:.2}°");
    // And with the record aligned to when the targets arrive, a pure
    // command delay leaves tracking as it was without one.
    assert!((servo - ideal).abs() < 1.0, "servo-side 20 ms {servo:.2}° vs ideal {ideal:.2}°");
}
