//! A take as a `.bvh`: the motion on a character's bones, for the engine's import (which makes a skeleton and an
//! animation of it) and for other tools.
//!
//! The file has the bones from the hips down, in metres, with no rotation at rest. Each frame is the character posed as
//! the capture's body ([`Character::pose_world`]) with one size for the whole take: the body's own size in a frame moves
//! with the noise of the capture. What the capture missed is what lies between the samples around it; a frame whose body
//! still lacks its pelvis or neck holds the pose before it.
//!
//! The format has no channels for a face, so each face value ([`FACE`]) is a joint of its own after the bones, on the
//! hips and with no length: `blend.` and the shape's name, and its value from 0 to 1 as its X position. The engine's
//! import makes a named curve of it and no bone; another tool shows a bone that it can drive a shape by.

use crate::character::Character;
use crate::processor::apply_calibration;
use crate::scene::build_scene;
use mocap_format::signal::nlerp;
use mocap_format::{ChannelKind, Take};
use nalgebra::{UnitQuaternion, Vector3};
use std::fmt::Write as _;

/// The part of a bone's length its tip has past the last joint.
const TIP: f64 = 0.4;

/// What the name of a face value's channel begins with, after its source's.
const FACE: &str = "blend.";

/// Where the hips are and how each bone is turned from rest, in the world.
struct Pose {
    hips: Vector3<f64>,
    turns: Vec<UnitQuaternion<f64>>,
    size: f64,
}

/// The face values of `take` that are not 0 all along: each one's name and its column. Of two sources with one of the
/// same name, the first.
fn faces(take: &Take) -> Vec<(String, usize)> {
    let mut faces: Vec<(String, usize)> = Vec::new();
    for (channel, column) in take.rig.channels.iter().zip(take.rig.column_offsets()) {
        let name = channel.name.rsplit('/').next().unwrap_or_default();
        let Some(shape) = name.strip_prefix(FACE) else {
            continue;
        };
        let moves = |value: &f32| value.is_finite() && value.abs() > 1e-4;
        if channel.kind != ChannelKind::Scalar || !take.columns[column].iter().any(moves) {
            continue;
        }
        let words = shape.split(|c: char| c.is_whitespace() || "{}".contains(c));
        let shape = words.filter(|w| !w.is_empty()).collect::<Vec<_>>();
        let shape = shape.join(" ");
        if !shape.is_empty() && !faces.iter().any(|(name, _)| *name == shape) {
            faces.push((shape, column));
        }
    }
    faces
}

/// `take` from its first sample on, with every gap filled: between two samples it goes from one to the other, and before
/// the first and after the last it stands still. A channel without any sample keeps none.
fn without_gaps(take: &Take) -> Take {
    let mut whole = Take {
        calibration: take.calibration.clone(),
        ..Take::new(take.meta.clone(), take.rig.clone())
    };
    let seen = |frame: &usize| take.columns.iter().any(|column| column[*frame].is_finite());
    let first = (0..take.frame_count())
        .find(seen)
        .unwrap_or(take.frame_count());
    for (to, from) in whole.columns.iter_mut().zip(&take.columns) {
        to.extend_from_slice(&from[first..]);
    }
    for (channel, at) in take.rig.channels.iter().zip(take.rig.column_offsets()) {
        let columns = &mut whole.columns[at..at + channel.kind.width()];
        let known: Vec<usize> = (0..columns[0].len())
            .filter(|&f| columns.iter().all(|c| c[f].is_finite()))
            .collect();
        let (Some(&start), Some(&end)) = (known.first(), known.last()) else {
            continue;
        };
        for column in &mut *columns {
            let (before, after) = (column[start], column[end]);
            column[..start].fill(before);
            column[end..].fill(after);
        }
        for gap in known.windows(2).filter(|pair| pair[1] - pair[0] > 1) {
            let [a, b] =
                [gap[0], gap[1]].map(|f| columns.iter().map(|c| c[f]).collect::<Vec<f32>>());
            for frame in gap[0] + 1..gap[1] {
                let share = (frame - gap[0]) as f32 / (gap[1] - gap[0]) as f32;
                let between: Vec<f32> = match channel.kind {
                    ChannelKind::Rotation4 => {
                        nlerp([a[0], a[1], a[2], a[3]], [b[0], b[1], b[2], b[3]], share).to_vec()
                    }
                    _ => a.iter().zip(&b).map(|(a, b)| a + (b - a) * share).collect(),
                };
                for (column, value) in columns.iter_mut().zip(between) {
                    column[frame] = value;
                }
            }
        }
    }
    whole
}

/// `take` as BVH text, on `character`.
///
/// # Errors
/// When no frame of the take has a body.
pub fn take_to_bvh(take: &Take, character: &Character) -> Result<String, String> {
    let take = &without_gaps(take);
    let bones = character.bones_from_hips();
    let mut poses: Vec<Pose> = Vec::new();
    let faces = faces(take);
    // The frames from the first with a body on, and the pose of each.
    let mut held: Vec<(usize, usize)> = Vec::new();
    for frame in 0..take.frame_count() {
        let Some(mut values) = take.frame(frame) else {
            continue;
        };
        if let Some(calibration) = &take.calibration {
            apply_calibration(&take.rig, calibration, &mut values);
        }
        let scene = build_scene(&take.rig, &values, 0.0, &[]);
        let body = scene.subject.map(|subject| subject.figure.body());
        if let Some((hips, turns, size)) = body.and_then(|body| character.turns_from_rest(&body)) {
            poses.push(Pose { hips, turns, size });
        }
        if let Some(last) = poses.len().checked_sub(1) {
            held.push((frame, last));
        }
    }
    if poses.is_empty() {
        return Err("no frame of the take has a body".into());
    }
    let mut sizes: Vec<f64> = poses.iter().map(|pose| pose.size).collect();
    sizes.sort_by(f64::total_cmp);
    let size = sizes[sizes.len() / 2];

    let mut text = String::from("HIERARCHY\n");
    write_bone(&mut text, character, &bones, &faces, 0, 0, size);
    let _ = write!(
        text,
        "MOTION\nFrames: {}\nFrame Time: {:.7}\n",
        held.len(),
        1.0 / take.meta.fps()
    );
    for (frame, pose) in held {
        let pose = &poses[pose];
        let hips = pose.hips;
        let _ = write!(text, "{:.5} {:.5} {:.5}", hips.x, hips.y, hips.z);
        // The order the hierarchy lists them in: depth first, as `bones` is.
        for &(bone, parent) in &bones {
            let turn = parent.map_or(pose.turns[bone], |parent| {
                pose.turns[parent].inverse() * pose.turns[bone]
            });
            let [z, x, y] = angles(&turn);
            let _ = write!(text, " {z:.4} {x:.4} {y:.4}");
        }
        for (_, column) in &faces {
            let value = Some(take.columns[*column][frame]).filter(|v| v.is_finite());
            let _ = write!(text, " {:.4}", value.unwrap_or(0.0));
        }
        text.push('\n');
    }
    Ok(text)
}

/// Bone `at` of `bones` and everything below it, with `faces` below the root.
fn write_bone(
    text: &mut String,
    character: &Character,
    bones: &[(usize, Option<usize>)],
    faces: &[(String, usize)],
    at: usize,
    depth: usize,
    size: f64,
) {
    let (bone, parent) = bones[at];
    let tab = "\t".repeat(depth);
    let offset = parent.map_or_else(Vector3::zeros, |parent| {
        character.rest_offset(parent, bone) * size
    });
    let (kind, moves, count) = if parent.is_none() {
        ("ROOT", "Xposition Yposition Zposition ", 6)
    } else {
        ("JOINT", "", 3)
    };
    let name: String = character
        .bone_name(bone)
        .split_whitespace()
        .collect::<Vec<_>>()
        .join("_");
    let _ = write!(
        text,
        "{tab}{kind} {name}\n{tab}{{\n{tab}\tOFFSET {:.5} {:.5} {:.5}\n{tab}\tCHANNELS {count} {moves}Zrotation Xrotation Yrotation\n",
        offset.x, offset.y, offset.z
    );
    let mut last = true;
    for child in at + 1..bones.len() {
        if bones[child].1 == Some(bone) {
            last = false;
            write_bone(text, character, bones, faces, child, depth + 1, size);
        }
    }
    if last {
        let tip = offset * TIP;
        let _ = write!(
            text,
            "{tab}\tEnd Site\n{tab}\t{{\n{tab}\t\tOFFSET {:.5} {:.5} {:.5}\n{tab}\t}}\n",
            tip.x, tip.y, tip.z
        );
    }
    if parent.is_none() {
        for (shape, _) in faces {
            let _ = write!(
                text,
                "\tJOINT {FACE}{shape}\n\t{{\n\t\tOFFSET 0 0 0\n\t\tCHANNELS 1 Xposition\n\t\tEnd Site\n\t\t{{\n\t\t\tOFFSET 0 0 0\n\t\t}}\n\t}}\n"
            );
        }
    }
    let _ = writeln!(text, "{tab}}}");
}

/// The degrees about Z, X and Y that make `turn` in that order.
fn angles(turn: &UnitQuaternion<f64>) -> [f64; 3] {
    let m = turn.to_rotation_matrix();
    let x = m[(2, 1)].clamp(-1.0, 1.0).asin();
    let (z, y) = if x.cos() > 1e-6 {
        ((-m[(0, 1)]).atan2(m[(1, 1)]), (-m[(2, 0)]).atan2(m[(2, 2)]))
    } else {
        // Z and Y turn about one line here: one of them says it all.
        (m[(1, 0)].atan2(m[(0, 0)]), 0.0)
    };
    [z, x, y].map(f64::to_degrees)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rigs::{vrm_humanoid, RigIndex};
    use crate::synthetic::synthetic_pose;
    use mocap_format::TakeMeta;
    use nalgebra::Vector3;

    fn turn_of([z, x, y]: [f64; 3]) -> UnitQuaternion<f64> {
        let about = |axis: Vector3<f64>, degrees: f64| {
            UnitQuaternion::from_scaled_axis(axis * degrees.to_radians())
        };
        about(Vector3::z(), z) * about(Vector3::x(), x) * about(Vector3::y(), y)
    }

    #[test]
    fn the_angles_are_the_turn() {
        for axis in [
            Vector3::new(0.3, -1.2, 0.5),
            Vector3::new(1.0, 2.0, -0.4),
            Vector3::new(std::f64::consts::FRAC_PI_2, 0.0, 0.0),
            Vector3::zeros(),
        ] {
            let turn = UnitQuaternion::from_scaled_axis(axis);
            assert!(turn_of(angles(&turn)).angle_to(&turn) < 1e-6, "{axis:?}");
        }
    }

    fn character() -> Character {
        Character::from_glb(include_bytes!("../../editor/assets/character.glb"))
            .expect("the character loads")
    }

    /// A take of the synthetic walker that misses the frames in `gap`.
    fn take(frames: usize, gap: std::ops::Range<usize>) -> Take {
        let rig = vrm_humanoid();
        let index = RigIndex::new(&rig);
        let mut take = Take::new(TakeMeta::new("walk", 60, 1), rig);
        for frame in 0..frames {
            let values = synthetic_pose(&index, frame as u64, 60.0);
            take.push_frame(&if gap.contains(&frame) {
                vec![f32::NAN; values.len()]
            } else {
                values
            });
        }
        take
    }

    /// The motion lines as numbers, and the words of the hierarchy.
    fn read(text: &str) -> (Vec<String>, Vec<Vec<f64>>) {
        let (hierarchy, motion) = text.split_once("MOTION\n").expect("both parts");
        let frames = motion.lines().skip(2).map(|line| {
            line.split(' ')
                .map(|n| n.parse().expect("a number"))
                .collect()
        });
        (
            hierarchy.split_whitespace().map(str::to_owned).collect(),
            frames.collect(),
        )
    }

    #[test]
    fn the_bones_in_the_file_are_where_the_character_has_them() {
        let (take, character) = (take(30, 0..0), character());
        let text = take_to_bvh(&take, &character).expect("it has a body");
        let (words, frames) = read(&text);
        assert_eq!(frames.len(), 30);
        let names: Vec<&String> = words
            .iter()
            .zip(&words[1..])
            .filter(|(word, _)| *word == "ROOT" || *word == "JOINT")
            .map(|(_, name)| name)
            .collect();
        let bones = character.bones_from_hips();
        // The walker blinks, and has no other look.
        assert_eq!(names.len(), bones.len() + 1);
        assert_eq!(*names[bones.len()], "blend.Blink");
        let blink = RigIndex::new(&take.rig).column("blend.Blink").expect("one");
        assert_eq!(
            words.iter().filter(|word| *word == "{").count(),
            words.iter().filter(|word| *word == "}").count()
        );

        for (index, frame) in frames.iter().enumerate() {
            assert_eq!(frame.len(), 3 + bones.len() * 3 + 1);
            let face = f64::from(take.columns[blink][index]);
            assert!((frame[3 + bones.len() * 3] - face).abs() < 1e-4);
            let values = take.frame(index).expect("a frame");
            let body = build_scene(&take.rig, &values, 0.0, &[])
                .subject
                .expect("a body")
                .figure
                .body();
            let (hips, turns, _) = character.turns_from_rest(&body).expect("a pose");
            assert!((hips - Vector3::new(frame[0], frame[1], frame[2])).norm() < 1e-4);
            // What a reader makes of the file: each bone's turn after its parent's.
            let mut world: Vec<Option<UnitQuaternion<f64>>> = vec![None; character.joint_count()];
            for (&(bone, parent), turn) in bones.iter().zip(frame[3..].chunks(3)) {
                let own = turn_of([turn[0], turn[1], turn[2]]);
                let turn = parent.map_or(own, |parent| {
                    world[parent].expect("parents come first") * own
                });
                assert!(
                    turn.angle_to(&turns[bone]) < 1e-3,
                    "{}",
                    character.bone_name(bone)
                );
                world[bone] = Some(turn);
            }
        }
    }

    #[test]
    fn it_begins_with_the_first_body_and_refuses_a_take_without_one() {
        let (_, frames) = read(&take_to_bvh(&take(12, 0..4), &character()).expect("it has a body"));
        assert_eq!(frames.len(), 8);
        assert!(take_to_bvh(&take(5, 0..5), &character()).is_err());
    }

    /// A phone in front of a face sends that and no body: the character stands, and nothing of the face is lost.
    #[test]
    fn a_face_without_a_body_stands_still() {
        let character = character();
        let rig = vrm_humanoid();
        let joy = RigIndex::new(&rig).column("blend.Joy").expect("one");
        let mut take = Take::new(TakeMeta::new("talk", 60, 1), rig);
        for frame in 0..10 {
            let mut values = vec![f32::NAN; take.rig.columns()];
            values[joy] = frame as f32 / 10.0;
            take.push_frame(&values);
        }
        let text = take_to_bvh(&take, &character).expect("it has a face");
        assert!(text.contains("JOINT blend.Joy\n") && !text.contains("blend.Blink"));
        let (_, frames) = read(&text);
        assert_eq!(frames.len(), 10);
        for (at, frame) in frames.iter().enumerate() {
            let (face, body) = frame.split_last().expect("values");
            assert!((face - at as f64 / 10.0).abs() < 1e-4);
            assert_eq!(body, &frames[0][..frame.len() - 1]);
        }
    }

    /// The hips stay on their way where the capture lost them, and no bone snaps to its rest.
    #[test]
    fn a_gap_is_what_lies_between() {
        let character = character();
        let [whole, lost] = [0..0, 10..16]
            .map(|gap| read(&take_to_bvh(&take(30, gap), &character).expect("it has a body")).1);
        assert_eq!(lost.len(), 30);
        for frame in 0..30 {
            let apart =
                |at: usize| (whole[frame][at] - lost[frame][at] + 180.0).rem_euclid(360.0) - 180.0;
            assert!(
                (0..3).all(|at| apart(at).abs() < 0.05),
                "the hips at {frame}"
            );
            assert!(
                (3..whole[frame].len() - 1).all(|at| apart(at).abs() < 15.0),
                "a bone at {frame}"
            );
        }
        assert_eq!(whole[9], lost[9]);
        assert_eq!(whole[16], lost[16]);
    }
}
