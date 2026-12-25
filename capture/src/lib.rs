//! Mocap capture (`pulsar.mocap`): sources, the frame bus, live processing and
//! the recorder. GPUI-free; every capture thread is a registered editor
//! service. Design: `.agents/MOCAP.md`.

mod anatomy;
mod blob;
mod bundle;
mod bus;
mod bvh;
mod calibration;
#[cfg(feature = "camera")]
mod camera;
mod character;
mod epipolar;
mod error;
mod estimator;
mod guide;
mod keypoints;
mod layout;
mod mix;
#[cfg(onnx_runtime)]
mod onnx;
#[cfg(all(feature = "pose", not(onnx_runtime)))]
#[path = "onnx_unavailable.rs"]
mod onnx;
pub mod osc;
mod processor;
mod recorder;
mod rigs;
mod scene;
mod sensor;
mod skeleton;
mod solver;
mod source;
mod sync;
mod synthetic;
mod vmc;
mod wand;

pub use anatomy::Anatomy;
pub use blob::{find_light, LightSpot, LightTracker};
pub use bundle::{
    bundle_adjust, Observation as BundleObservation, Options as BundleOptions,
    Report as BundleReport,
};
pub use bus::{BusStats, PoseBus, VideoMailbox};
pub use bvh::take_to_bvh;
pub use calibration::{
    CalibrationError, Calibrator, CameraModel, CameraRig, CameraSpec, Check, HoldAverager,
    PairReport, MAX_RMS_PX, MIN_SAMPLES, SAMPLES_TARGET,
};
#[cfg(feature = "camera")]
pub use camera::{enumerate_cameras, CameraInfo, CameraMode, CameraSource};
pub use character::{BodyPoints, Bone, Character, CharacterError, Side, Vertex as CharacterVertex};
pub use error::CaptureError;
pub use estimator::{EstimatorFactory, EstimatorSource, PoseEstimator};
pub use frame::{PixelFormat, PoseFrame, VideoFrame};
pub use guide::{Features, Guide, GuideState, Step};
pub use keypoints::{
    coco17_rig, decode_single_person, letterbox_rgb, Letterbox, COCO17, COCO17_EDGES,
};
pub use layout::{arrange, model_for, rig_from_placements, Arrangement, Placement};
pub use mix::{merge_rigs, MixInput, Mixer, DEFAULT_DELAY_S, DEFAULT_RATE_HZ, MAX_SYNC_LAG_S};
#[cfg(feature = "pose")]
pub use onnx::OnnxPoseEstimator;
pub use processor::{apply_calibration, calibrate_neutral, FilterSettings, Processor};
pub use recorder::{RecordStats, Recorder, MAX_HOLD_S};
pub use rigs::{vrm_humanoid, RigIndex, VRM_BLENDSHAPES};
pub use scene::{
    build_scene, lift_keypoints, CameraInput, Contribution, FigureSource, Scene, SceneAxes,
    SceneCamera, SceneFigure, Subject,
};
pub use sensor::{sensor_rig, OscSensorSource, SensorChannel, SensorDecoder};
pub use skeleton::{rest_offset, Skeleton};
pub use solver::{BodySolver, Solved, LINK_COUNT};
pub use source::{
    spawn_capture_loop, CaptureSource, SessionClock, SourceDescriptor, SourceKind, SourceShared,
    SourceSink, SourceState, SourceStatus,
};
pub use sync::{estimate_offset, ColumnPlan, History, SyncEstimate};
pub use synthetic::{axis_angle, synthetic_pose, SyntheticSource};
pub use vmc::{VmcDecoder, VmcSource};
pub use wand::{
    WandCalibrator, WandError, WandResult, MAX_SAMPLES as WAND_MAX_SAMPLES,
    MIN_SAMPLES as WAND_MIN_SAMPLES, SAMPLES_TARGET as WAND_SAMPLES_TARGET,
};

mod frame;
