//! `OnnxPoseEstimator` where there is no ONNX Runtime to link (`build.rs`,
//! `onnx_runtime`): the same calls as `onnx.rs`, which say why there is no body
//! tracking. No value of the type can exist.

use crate::estimator::PoseEstimator;
use crate::frame::VideoFrame;
use mocap_format::RigProfile;

const UNAVAILABLE: &str =
    "Body tracking is not available on this platform: ONNX Runtime has no build for it.";

/// A loaded keypoint model. This platform cannot load one.
pub enum OnnxPoseEstimator {}

impl OnnxPoseEstimator {
    /// Always the reason no model can be loaded.
    pub fn bundled() -> Option<Result<Self, String>> {
        Some(Err(UNAVAILABLE.to_owned()))
    }

    /// Always the reason no model can be loaded.
    pub fn from_bytes(_bytes: &[u8], _name: &str) -> Result<Self, String> {
        Err(UNAVAILABLE.to_owned())
    }
}

impl PoseEstimator for OnnxPoseEstimator {
    fn rig(&self) -> RigProfile {
        match *self {}
    }

    fn name(&self) -> &str {
        match *self {}
    }

    fn estimate(&mut self, _frame: &VideoFrame) -> Option<Vec<f32>> {
        match *self {}
    }
}
