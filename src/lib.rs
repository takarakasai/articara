// Re-export modules for integration tests.
pub use legged_estimation::attitude_estimator;
pub mod biped;
pub mod camera;
pub mod chicken_head;
pub mod collision;
pub mod dynamics;
pub mod estimator;
pub mod format;
// `policy-sim` exists for the `go2_policy_sim` example; the library itself
// doesn't call `policy-runtime`, which would otherwise read as unused.
#[cfg(feature = "policy-sim")]
use policy_runtime as _;
pub mod gait;
pub mod gltf_io;
pub mod history;
pub mod isaac;
pub use legged_estimation::leg_odometry;
pub mod mesh_ops;
pub mod mesh_paths;
pub mod mjcf;
pub mod motion;
pub mod motion_export;
pub mod motion_run;
/// Headless MuJoCo runs of a motion (see [`motion_sim::simulate`]).
#[cfg(feature = "mujoco")]
pub mod motion_sim;
#[cfg(feature = "mujoco")]
pub mod mujoco_sim;
#[cfg(feature = "mujoco")]
pub mod mujoco_version;
pub mod primitives;
pub mod rbd;
pub mod robot;
#[cfg(feature = "scripting")]
pub mod scripting;
#[cfg(feature = "scripting")]
pub mod scripting_model;
pub mod sdf;
pub mod standing_gesture;
pub mod usd;
pub mod usd_import;
#[cfg(feature = "mujoco")]
pub mod wbc_pipeline;

/// Joint-limit checking for the loaded pose (see [`joint_limits::check`]).
pub mod joint_limits;

/// Live gait viewer: subscribe to a `go2-gait-runner --viz` Zenoh stream and
/// drive the loaded model in real time. See [`viz_feed`].
#[cfg(feature = "viz")]
pub mod viz_feed;

// Note: app.rs and renderer.rs are not exported here because they
// depend on glow/egui context which is not available in tests.
