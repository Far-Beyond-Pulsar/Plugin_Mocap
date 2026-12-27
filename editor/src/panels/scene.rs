//! The scene panel: the final fused picture of everything captured. Every body,
//! every camera's tracked person, every sensor and every camera in one orbitable
//! 3D view, built by `mocap_capture::build_scene` from all running sources (or
//! from the take at the playhead).

use super::scene_mesh::SceneMesh;
use crate::character_view::View;
use crate::model::SessionModel;
use crate::paint::{pt, stroke_polyline};
use gpui::prelude::*;
use gpui::*;
use mocap_capture::{FigureSource, Scene};
use rust_i18n::t;
use ui::button::{Button, ButtonVariants as _};
use ui::dock::{Panel, PanelEvent};
use ui::PixelsExt as _;
use ui::Sizable as _;
use ui::{h_flex, v_flex, ActiveTheme};

/// Metres of stage the view fits at zoom 1.
const VIEW_HEIGHT_M: f32 = 2.6;
/// The orbit pivot: the middle of the stage.
const PIVOT: [f32; 3] = [0.0, 0.9, 0.5];

/// The scene, orbitable.
pub struct ScenePanel {
    model: Entity<SessionModel>,
    focus_handle: FocusHandle,
    yaw: f32,
    pitch: f32,
    zoom: f32,
    drag: Option<Point<Pixels>>,
    mesh: SceneMesh,
    /// Draw the skinned character (else the stick figure).
    show_mesh: bool,
    /// What went wrong loading a character the user chose.
    note: Option<String>,
    /// The character being read; a newer pick replaces it.
    loading: Option<Task<()>>,
}

impl ScenePanel {
    /// Asks for a humanoid glTF (.glb) and shows it in place of the bundled character.
    fn choose_character(&mut self, cx: &mut Context<Self>) {
        let picked = cx.prompt_for_paths(PathPromptOptions {
            files: true,
            directories: false,
            multiple: false,
            prompt: Some(t!("Mocap.Dialog.ChooseCharacter").to_string().into()),
        });
        cx.spawn(async move |this, cx| {
            let Ok(Ok(Some(paths))) = picked.await else {
                return;
            };
            let Some(path) = paths.into_iter().next() else {
                return;
            };
            let _ = this.update(cx, |this, cx| this.load_character(path, cx));
        })
        .detach();
    }

    /// Show the character in the file at `path`. A file picked later replaces
    /// this one, however long each takes to read.
    fn load_character(&mut self, path: std::path::PathBuf, cx: &mut Context<Self>) {
        // A character file can be large: read and decoded off this thread.
        let read = cx.background_executor().spawn(async move {
            engine_fs::virtual_fs::read_file(&path)
                .map_err(|e| {
                    t!("Mocap.Error.CouldNotRead", path = path.display(), error = e).to_string()
                })
                .and_then(|bytes| {
                    mocap_capture::Character::from_glb(&bytes).map_err(|e| e.to_string())
                })
        });
        self.loading = Some(cx.spawn(async move |this, cx| {
            let loaded = read.await;
            let _ = this.update(cx, |this, cx| {
                match loaded {
                    Ok(character) => {
                        let character = std::sync::Arc::new(character);
                        this.model
                            .update(cx, |model, _| model.choose_character(character));
                        this.note = None;
                    }
                    Err(error) => this.note = Some(error),
                }
                cx.notify();
            });
        }));
    }
}

impl ScenePanel {
    pub fn new(model: Entity<SessionModel>, cx: &mut Context<Self>) -> Self {
        cx.observe(&model, |_, _, cx| cx.notify()).detach();
        Self {
            model,
            focus_handle: cx.focus_handle(),
            yaw: 0.45,
            pitch: 0.2,
            zoom: 1.0,
            drag: None,
            mesh: SceneMesh::default(),
            show_mesh: true,
            note: None,
            loading: None,
        }
    }
}

/// Rotates `p` by yaw about Y then pitch about X; returns (x, y, depth).
fn orbit(p: [f32; 3], yaw: f32, pitch: f32) -> [f32; 3] {
    let (sy, cy) = yaw.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let x = p[0] * cy + p[2] * sy;
    let z = -p[0] * sy + p[2] * cy;
    [x, p[1] * cp - z * sp, p[1] * sp + z * cp]
}

struct Drawn {
    scene: Scene,
    /// The mesh is showing the subject, so the stick figure is left out.
    hide_figure: bool,
    yaw: f32,
    pitch: f32,
    zoom: f32,
}

struct Palette {
    floor: Hsla,
    centre: Hsla,
    left: Hsla,
    right: Hsla,
    filled: Hsla,
    axes: [Hsla; 3],
    camera: Hsla,
}

fn finite(p: &[f32; 3]) -> bool {
    p.iter().all(|v| v.is_finite())
}

fn paint_scene(bounds: Bounds<Pixels>, drawn: &Drawn, palette: &Palette, window: &mut Window) {
    let scale = drawn.zoom * bounds.size.height.as_f32() / VIEW_HEIGHT_M;
    let (cx, cy) = (
        bounds.origin.x.as_f32() + bounds.size.width.as_f32() * 0.5,
        bounds.origin.y.as_f32() + bounds.size.height.as_f32() * 0.5,
    );
    let project = |p: [f32; 3]| {
        let o = orbit(
            [p[0] - PIVOT[0], p[1] - PIVOT[1], p[2] - PIVOT[2]],
            drawn.yaw,
            drawn.pitch,
        );
        pt(cx + o[0] * scale, cy - o[1] * scale)
    };
    let line = |window: &mut Window, a: [f32; 3], b: [f32; 3], width: f32, color: Hsla| {
        if finite(&a) && finite(&b) {
            stroke_polyline(window, &[project(a), project(b)], width, color);
        }
    };
    for i in -6..=6 {
        let t = i as f32 * 0.5;
        line(window, [t, 0.0, -3.5], [t, 0.0, 3.5], 1.0, palette.floor);
        line(
            window,
            [-3.0, 0.0, t * 7.0 / 6.0],
            [3.0, 0.0, t * 7.0 / 6.0],
            1.0,
            palette.floor,
        );
    }
    if let (Some(subject), false) = (&drawn.scene.subject, drawn.hide_figure) {
        let figure = &subject.figure;
        let flat = figure.source == FigureSource::Keypoints;
        let opacity = if flat { 0.8 } else { 1.0 };
        let tint = |joint: usize| {
            let name = figure.names.get(joint).map_or("", String::as_str);
            let bone = name.rsplit('/').next().unwrap_or(name);
            if figure.from_keypoints.contains(&joint) {
                palette.filled
            } else if bone.starts_with("Left") || bone.starts_with("left_") {
                palette.left
            } else if bone.starts_with("Right") || bone.starts_with("right_") {
                palette.right
            } else {
                palette.centre
            }
        };
        for &(a, b) in &figure.bones {
            if let (Some(pa), Some(pb)) = (figure.joints.get(a), figure.joints.get(b)) {
                line(window, *pa, *pb, 2.5, tint(b).opacity(opacity));
            }
        }
        for (index, joint) in figure.joints.iter().enumerate().filter(|(_, j)| finite(j)) {
            let at = project(*joint);
            let half = if figure.from_keypoints.contains(&index) {
                4.0
            } else {
                2.5
            };
            window.paint_quad(fill(
                Bounds::new(
                    point(at.x - px(half), at.y - px(half)),
                    size(px(half * 2.0), px(half * 2.0)),
                ),
                tint(index).opacity(opacity),
            ));
        }
    }
    for gizmo in &drawn.scene.axes {
        for (axis, color) in gizmo.axes.iter().zip(palette.axes) {
            let tip = [
                gizmo.origin[0] + axis[0],
                gizmo.origin[1] + axis[1],
                gizmo.origin[2] + axis[2],
            ];
            line(window, gizmo.origin, tip, 3.0, color);
        }
    }
    for camera in &drawn.scene.cameras {
        let (p, f) = (camera.position, camera.forward);
        let len = (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt().max(1e-6);
        let f = [f[0] / len, f[1] / len, f[2] / len];
        // Right and up from the forward direction and the world up.
        let right = [f[2], 0.0, -f[0]];
        let rl = (right[0] * right[0] + right[2] * right[2]).sqrt().max(1e-6);
        let right = [right[0] / rl, 0.0, right[2] / rl];
        let up = [
            right[1] * f[2] - right[2] * f[1],
            right[2] * f[0] - right[0] * f[2],
            right[0] * f[1] - right[1] * f[0],
        ];
        let at = |r: f32, u: f32| {
            [
                p[0] + f[0] * 0.5 + right[0] * r + up[0] * u,
                p[1] + f[1] * 0.5 + right[1] * r + up[1] * u,
                p[2] + f[2] * 0.5 + right[2] * r + up[2] * u,
            ]
        };
        let corners = [
            at(-0.3, 0.18),
            at(0.3, 0.18),
            at(0.3, -0.18),
            at(-0.3, -0.18),
        ];
        let color = if camera.calibrated {
            palette.filled
        } else {
            palette.camera
        };
        for (i, corner) in corners.iter().enumerate() {
            line(window, p, *corner, 1.5, color);
            line(window, *corner, corners[(i + 1) % 4], 1.5, color);
        }
    }
}

impl EventEmitter<PanelEvent> for ScenePanel {}

impl Focusable for ScenePanel {
    fn focus_handle(&self, _cx: &App) -> FocusHandle {
        self.focus_handle.clone()
    }
}

impl Panel for ScenePanel {
    fn panel_name(&self) -> &'static str {
        "mocap-scene"
    }

    fn title(&self, _window: &Window, _cx: &App) -> AnyElement {
        div()
            .text_sm()
            .child(t!("Mocap.Panel.Scene").to_string())
            .into_any_element()
    }

    fn dump(&self, _cx: &App) -> ui::dock::PanelState {
        ui::dock::PanelState {
            panel_name: self.panel_name().to_string(),
            ..Default::default()
        }
    }

    fn inner_padding(&self, _cx: &App) -> bool {
        false
    }
}

impl ScenePanel {
    /// One legend row per thing in the scene.
    fn legend(scene: &Scene, palette: &Palette, theme: &ui::Theme) -> Vec<AnyElement> {
        let row = |color: Hsla, text: String| {
            h_flex()
                .gap_1()
                .items_center()
                .child(div().size(px(8.)).flex_shrink_0().bg(color))
                .child(
                    div()
                        .flex_1()
                        .min_w_0()
                        .text_xs()
                        .text_color(theme.foreground)
                        .child(text),
                )
                .into_any_element()
        };
        let mut rows = Vec::new();
        if let Some(subject) = &scene.subject {
            let kind = match subject.figure.source {
                FigureSource::Skeleton => t!("Mocap.Scene.Fused").to_string(),
                FigureSource::Keypoints => t!("Mocap.Scene.Keypoints").to_string(),
                FigureSource::Triangulated => t!("Mocap.Scene.Triangulated").to_string(),
            };
            rows.push(row(palette.centre, format!("{}: {kind}", subject.label)));
            rows.extend(
                subject
                    .contributions
                    .iter()
                    .map(|c| row(palette.left, format!("  {} <- {}", c.what, c.source))),
            );
            if !subject.figure.from_keypoints.is_empty() {
                rows.push(row(
                    palette.filled,
                    format!(
                        "  {}",
                        t!(
                            "Mocap.Scene.Filled",
                            count = subject.figure.from_keypoints.len()
                        )
                        .to_string()
                    ),
                ));
            }
        }
        rows.extend(scene.axes.iter().map(|a| {
            row(
                palette.axes[0],
                t!("Mocap.Scene.Sensor", label = a.label).to_string(),
            )
        }));
        rows.extend(scene.cameras.iter().map(|c| {
            let (color, note) = if c.calibrated {
                (
                    palette.filled,
                    t!("Mocap.Scene.CameraCalibrated", label = c.label).to_string(),
                )
            } else {
                (
                    palette.camera,
                    t!("Mocap.Scene.CameraUnknown", label = c.label).to_string(),
                )
            };
            row(color, note)
        }));
        rows
    }
}

impl Render for ScenePanel {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let theme = cx.theme().clone();
        let scene = self.model.read(cx).current_scene();
        let view = View {
            yaw: self.yaw,
            pitch: self.pitch,
            height_m: VIEW_HEIGHT_M / self.zoom,
            pivot: PIVOT,
        };
        let background = {
            let c = theme.background.to_rgb();
            [f64::from(c.r), f64::from(c.g), f64::from(c.b)]
        };
        let figure = scene
            .subject
            .as_ref()
            .map(|s| &s.figure)
            .filter(|_| self.show_mesh);
        let character = self.model.read(cx).character();
        let (surface, mesh_drawn) = self
            .mesh
            .element(window, &view, background, character, figure);
        let palette = Palette {
            floor: theme.border.opacity(0.6),
            centre: theme.foreground.opacity(0.9),
            left: theme.info,
            right: theme.warning,
            filled: theme.success,
            axes: [theme.danger, theme.success, theme.info],
            camera: theme.muted_foreground,
        };
        let legend = Self::legend(&scene, &palette, &theme);
        let note = self.note.clone();
        let empty = scene.is_empty();
        let drawn = Drawn {
            scene,
            hide_figure: mesh_drawn,
            yaw: self.yaw,
            pitch: self.pitch,
            zoom: self.zoom,
        };
        v_flex()
            .size_full()
            .relative()
            .bg(theme.background)
            .on_mouse_down(
                MouseButton::Left,
                cx.listener(|this, event: &MouseDownEvent, _, _| this.drag = Some(event.position)),
            )
            .on_mouse_up(
                MouseButton::Left,
                cx.listener(|this, _: &MouseUpEvent, _, _| this.drag = None),
            )
            .on_mouse_move(cx.listener(|this, event: &MouseMoveEvent, _, cx| {
                let Some(last) = this.drag else { return };
                if !event.dragging() {
                    this.drag = None;
                    return;
                }
                this.yaw += (event.position.x - last.x).as_f32() * 0.01;
                this.pitch =
                    (this.pitch + (event.position.y - last.y).as_f32() * 0.01).clamp(-1.4, 1.4);
                this.drag = Some(event.position);
                cx.notify();
            }))
            .on_scroll_wheel(cx.listener(|this, event: &ScrollWheelEvent, _, cx| {
                let dy = match event.delta {
                    ScrollDelta::Pixels(p) => p.y.as_f32(),
                    ScrollDelta::Lines(l) => l.y * 20.0,
                };
                this.zoom = (this.zoom * (1.0 + dy * 0.002)).clamp(0.3, 6.0);
                cx.notify();
            }))
            .child(div().absolute().inset_0().child(surface))
            .child(
                canvas(
                    |bounds, _, _| bounds,
                    move |_, bounds, window, _| paint_scene(bounds, &drawn, &palette, window),
                )
                .size_full(),
            )
            .child(
                div().absolute().top_1().right_2().child(
                    h_flex()
                        .gap_1()
                        .child(
                            Button::new("scene-character")
                                .label(t!("Mocap.Scene.Character").to_string())
                                .ghost()
                                .xsmall()
                                .on_click(cx.listener(|this, _, _, cx| this.choose_character(cx))),
                        )
                        .child(
                            Button::new("scene-mesh")
                                .label(if self.show_mesh {
                                    t!("Mocap.Scene.ShowSkeleton").to_string()
                                } else {
                                    t!("Mocap.Scene.ShowCharacter").to_string()
                                })
                                .ghost()
                                .xsmall()
                                .on_click(cx.listener(|this, _, _, cx| {
                                    this.show_mesh = !this.show_mesh;
                                    cx.notify();
                                })),
                        ),
                ),
            )
            .child(
                v_flex()
                    .absolute()
                    .top_2()
                    .left_2()
                    .right_2()
                    .gap_0p5()
                    .child(
                        div()
                            .text_xs()
                            .text_color(theme.muted_foreground)
                            .child(if empty {
                                t!("Mocap.Scene.Empty").to_string()
                            } else {
                                t!("Mocap.Scene.Controls").to_string()
                            }),
                    )
                    .children(note.map(|n| div().text_xs().text_color(theme.danger).child(n)))
                    .children(legend),
            )
    }
}

#[cfg(test)]
mod pick_tests {
    use gpui::{AppContext as _, TestAppContext};

    use core::prelude::v1::test;

    use super::*;

    #[gpui::test]
    fn the_newest_character_picked_wins(cx: &mut TestAppContext) {
        let model = cx.new(|_| SessionModel::new("does-not-exist.mocap".into()));
        let panel = cx.new(|cx| ScenePanel::new(model, cx));
        panel.update(cx, |panel, cx| {
            panel.load_character("first.glb".into(), cx);
            panel.load_character("second.glb".into(), cx);
        });
        cx.run_until_parked();
        panel.read_with(cx, |panel, _| {
            let note = panel.note.as_deref().expect("neither file is there");
            assert!(note.contains("second.glb"), "{note}");
        });
    }
}
