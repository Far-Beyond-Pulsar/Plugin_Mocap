//! The project's motion capture settings (`project.mocap`): what a capture
//! session starts with and how new sources and takes are set up.
//!
//! Smoothing seeds a session when it opens (the session's own controls change
//! it from there); the rest is read when a source is added or the sources'
//! merge starts.

use engine_state::settings::{
    ConfigManager, ConfigValue, DropdownOption, FieldType, NamespaceSchema, SchemaEntry, Validator,
    NS_PROJECT,
};
use mocap_capture::FilterSettings;

/// The project settings owner.
pub const OWNER: &str = "mocap";

/// The frame rates offered for takes.
const FRAME_RATES: [i64; 5] = [24, 30, 60, 90, 120];

/// The camera modes offered: width, height, frames a second.
const CAMERA_MODES: [(u32, u32, u32); 6] = [
    (640, 480, 30),
    (1280, 720, 30),
    (1280, 720, 60),
    (1920, 1080, 30),
    (1920, 1080, 60),
    (3840, 2160, 30),
];

fn camera_value((width, height, fps): (u32, u32, u32)) -> String {
    format!("{width}x{height}@{fps}")
}

/// What a capture session is set up with.
#[derive(Clone, Debug, PartialEq)]
pub struct MocapSettings {
    /// The smoothing a session opens with.
    pub filter: FilterSettings,
    /// Frames a second new takes record, and the rate the sources are merged
    /// at.
    pub record_fps: u32,
    /// Seconds the merge waits behind the newest sample, so late sources are
    /// still sampled in step.
    pub mix_delay_s: f64,
    /// The first port a VMC listener takes; further ones the next free.
    pub vmc_port: u16,
    /// The first port offered to OSC sensors.
    pub sensor_port: u16,
    /// The capture mode a camera is asked for (width, height, fps; it picks
    /// the closest it offers).
    pub camera: (u32, u32, u32),
    /// The pose model (an ONNX file) trackers use, a path in the project or
    /// absolute; empty: `PULSAR_MOCAP_POSE_MODEL`, else
    /// `.pulsar/models/pose.onnx`.
    pub pose_model: String,
}

impl Default for MocapSettings {
    fn default() -> Self {
        Self {
            filter: FilterSettings::default(),
            record_fps: 60,
            mix_delay_s: mocap_capture::DEFAULT_DELAY_S,
            vmc_port: 39539,
            sensor_port: 9100,
            camera: (1280, 720, 30),
            pose_model: String::new(),
        }
    }
}

impl MocapSettings {
    /// The `project.mocap` values in `config`, the default for any that is
    /// missing or of another type.
    pub fn from_config(config: &ConfigManager) -> Self {
        let defaults = Self::default();
        let get = |key: &str| config.get(NS_PROJECT, OWNER, key).ok();
        let float =
            |key: &str, default: f64| get(key).and_then(|v| v.as_float().ok()).unwrap_or(default);
        let int =
            |key: &str, default: i64| get(key).and_then(|v| v.as_int().ok()).unwrap_or(default);
        let port = |key: &str, default: u16| {
            u16::try_from(int(key, i64::from(default))).unwrap_or(default)
        };
        let text = |key: &str| get(key).and_then(|v| v.as_str().ok().map(str::to_owned));
        Self {
            filter: FilterSettings {
                enabled: get("smoothing")
                    .and_then(|v| v.as_bool().ok())
                    .unwrap_or(defaults.filter.enabled),
                min_cutoff: float("smoothing_cutoff", f64::from(defaults.filter.min_cutoff)) as f32,
                beta: float("smoothing_beta", f64::from(defaults.filter.beta)) as f32,
            },
            record_fps: int("record_fps", i64::from(defaults.record_fps)).clamp(10, 240) as u32,
            mix_delay_s: float("mix_delay_ms", defaults.mix_delay_s * 1000.0) / 1000.0,
            vmc_port: port("vmc_port", defaults.vmc_port),
            sensor_port: port("sensor_port", defaults.sensor_port),
            camera: text("camera_mode")
                .and_then(|value| {
                    CAMERA_MODES
                        .into_iter()
                        .find(|&mode| camera_value(mode) == value)
                })
                .unwrap_or(defaults.camera),
            pose_model: text("pose_model")
                .map(|path| path.trim().to_owned())
                .unwrap_or(defaults.pose_model),
        }
    }
}

fn slider(
    description: &str,
    label: &str,
    page: &str,
    default: f64,
    (min, max, step): (f64, f64, f64),
) -> SchemaEntry {
    SchemaEntry::new(description, ConfigValue::Float(default))
        .label(label)
        .page(page)
        .field_type(FieldType::Slider { min, max, step })
        .validator(Validator::float_range(min, max))
}

fn port(description: &str, label: &str, default: u16) -> SchemaEntry {
    SchemaEntry::new(description, i64::from(default))
        .label(label)
        .page("Sources")
        .field_type(FieldType::NumberInput {
            min: Some(1024.0),
            max: Some(65535.0),
            step: Some(1.0),
        })
        .validator(Validator::int_range(1024, 65535))
}

/// Register the `project.mocap` settings.
pub fn register(cfg: &'static ConfigManager) {
    let defaults = MocapSettings::default();
    let schema = NamespaceSchema::new("Motion Capture", "How capture sessions are set up")
        .setting(
            "smoothing",
            SchemaEntry::new(
                "A capture session opens with live smoothing on. Takes always store raw samples",
                defaults.filter.enabled,
            )
            .label("Smoothing")
            .page("Smoothing")
            .field_type(FieldType::Checkbox),
        )
        .setting(
            "smoothing_cutoff",
            slider(
                "The smoothing's cutoff at rest, in Hz: lower is smoother",
                "Resting Cutoff (Hz)",
                "Smoothing",
                f64::from(defaults.filter.min_cutoff),
                (0.1, 10.0, 0.1),
            ),
        )
        .setting(
            "smoothing_beta",
            slider(
                "How much fast motion opens the filter up: higher lags less",
                "Speed Responsiveness",
                "Smoothing",
                f64::from(defaults.filter.beta),
                (0.0, 2.0, 0.05),
            ),
        )
        .setting(
            "record_fps",
            SchemaEntry::new(
                "Frames a second new takes record, and the rate the sources are merged at",
                i64::from(defaults.record_fps),
            )
            .label("Recording Frame Rate")
            .page("Recording")
            .field_type(FieldType::Dropdown {
                options: FRAME_RATES
                    .iter()
                    .map(|fps| DropdownOption::new(format!("{fps} fps"), fps.to_string()))
                    .collect(),
            })
            .validator(Validator::int_range(10, 240)),
        )
        .setting(
            "mix_delay_ms",
            slider(
                "How far behind the newest sample the sources are merged, in milliseconds: \
                 longer tolerates later sources, and delays the live view",
                "Merge Delay (ms)",
                "Recording",
                defaults.mix_delay_s * 1000.0,
                (0.0, 500.0, 5.0),
            ),
        )
        .setting(
            "camera_mode",
            SchemaEntry::new(
                "The capture mode a camera is asked for; it picks the closest it offers",
                camera_value(defaults.camera).as_str(),
            )
            .label("Camera Mode")
            .page("Sources")
            .field_type(FieldType::Dropdown {
                options: CAMERA_MODES
                    .iter()
                    .map(|&mode| {
                        let (width, height, fps) = mode;
                        DropdownOption::new(
                            format!("{width} x {height}, {fps} fps"),
                            camera_value(mode),
                        )
                    })
                    .collect(),
            })
            .validator(Validator::string_one_of(CAMERA_MODES.map(camera_value))),
        )
        .setting(
            "vmc_port",
            port(
                "The first port a VMC listener takes; further ones take the next free",
                "VMC Port",
                defaults.vmc_port,
            ),
        )
        .setting(
            "sensor_port",
            port(
                "The first port offered to OSC sensors",
                "Sensor Port",
                defaults.sensor_port,
            ),
        )
        .setting(
            "pose_model",
            SchemaEntry::new(
                "The pose model (an ONNX file) camera trackers use, in the project or an \
                 absolute path. Empty: PULSAR_MOCAP_POSE_MODEL, else \
                 .pulsar/models/pose.onnx",
                defaults.pose_model.as_str(),
            )
            .label("Pose Model")
            .page("Sources")
            .field_type(FieldType::TextInput {
                placeholder: Some(".pulsar/models/pose.onnx".to_owned()),
                multiline: false,
            }),
        );
    let _ = cfg.register(NS_PROJECT, OWNER, schema);
}

#[cfg(test)]
mod tests {
    use super::*;

    fn config() -> &'static ConfigManager {
        let config: &'static ConfigManager = Box::leak(Box::new(ConfigManager::new()));
        register(config);
        config
    }

    #[test]
    fn the_schema_defaults_are_the_default_settings() {
        assert_eq!(
            MocapSettings::from_config(config()),
            MocapSettings::default()
        );
    }

    #[test]
    fn every_setting_reaches_the_configuration() {
        for (key, value) in [
            ("smoothing", ConfigValue::Bool(false)),
            ("smoothing_cutoff", ConfigValue::Float(3.0)),
            ("smoothing_beta", ConfigValue::Float(1.0)),
            ("record_fps", ConfigValue::Int(30)),
            ("mix_delay_ms", ConfigValue::Float(200.0)),
            ("vmc_port", ConfigValue::Int(40000)),
            ("sensor_port", ConfigValue::Int(9200)),
            ("camera_mode", ConfigValue::String("640x480@30".into())),
            ("pose_model", ConfigValue::String("models/pose.onnx".into())),
        ] {
            let config = config();
            config
                .owner_handle(NS_PROJECT, OWNER)
                .unwrap()
                .set(key, value)
                .unwrap();
            assert_ne!(
                MocapSettings::from_config(config),
                MocapSettings::default(),
                "`{key}` reaches nothing"
            );
        }
    }
}
