//! The Setup panel: how the cameras are placed and calibrated, step by step, in one scrolling
//! column: the cameras that are ready, the method (with its illustration), its numbers, then the
//! action, the guided movements and the result. A dockable tab, not an overlay.

use crate::diagrams::Diagram;
use crate::model::{CalibrationMethod, CalibrationPhase, SessionModel};
use editor_task_queue::{TaskDescription, TaskDuration};
use gpui::prelude::*;
use gpui::*;
use mocap_capture::{Arrangement, GuideState, Step, MIN_SAMPLES, SAMPLES_TARGET};
use rust_i18n::t;
use ui::button::{Button, ButtonVariants as _};
use ui::dock::{Panel, PanelEvent};
use ui::{h_flex, v_flex, ActiveTheme, Disableable as _, Selectable as _, Sizable as _};
use ui_common::in_task::InTask as _;

/// The calibration and camera setup.
pub struct SetupPanel {
    model: Entity<SessionModel>,
    focus_handle: FocusHandle,
    /// The "space to keep clear" picture is shown.
    show_space: bool,
}

impl SetupPanel {
    pub fn new(model: Entity<SessionModel>, cx: &mut Context<Self>) -> Self {
        cx.observe(&model, |_, _, cx| cx.notify()).detach();
        cx.in_task(
            TaskDescription::new("Decode setup illustrations", "assets", TaskDuration::Short),
            |_| Diagram::decode_all(),
            |_, (), cx| cx.notify(),
        )
        .detach();
        Self {
            model,
            focus_handle: cx.focus_handle(),
            show_space: false,
        }
    }
}

/// A titled block of the column.
fn section(title: String, cx: &App) -> Div {
    v_flex()
        .px_2()
        .py_1p5()
        .gap_1()
        .border_b_1()
        .border_color(cx.theme().border)
        .child(
            div()
                .text_xs()
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(cx.theme().muted_foreground)
                .child(title),
        )
}

/// An illustration that opens enlarged when clicked.
fn picture(
    model: &Entity<SessionModel>,
    diagram: Diagram,
    image: std::sync::Arc<RenderImage>,
) -> impl IntoElement {
    let model = model.clone();
    div()
        .id(SharedString::from(format!("picture-{diagram:?}")))
        .w_full()
        .aspect_ratio(1.6)
        .cursor_pointer()
        .tooltip(|window, cx| {
            ui::tooltip::Tooltip::new(t!("Mocap.Setup.Enlarge").to_string()).build(window, cx)
        })
        .on_click(move |_, _, cx| {
            model.update(cx, |m, cx| {
                m.preview = Some(diagram);
                cx.notify();
            });
        })
        .child(img(image).size_full().object_fit(ObjectFit::Contain))
}

fn note(text: impl Into<SharedString>, cx: &App) -> Div {
    div()
        .text_xs()
        .text_color(cx.theme().muted_foreground)
        .child(text.into())
}

fn action(
    model: &Entity<SessionModel>,
    id: &'static str,
    label: String,
    run: impl Fn(&mut SessionModel) + 'static,
) -> Button {
    let model = model.clone();
    Button::new(id)
        .label(label)
        .small()
        .on_click(move |_, _, cx| {
            model.update(cx, |m, cx| {
                run(m);
                cx.notify();
            });
        })
}

fn describe(method: CalibrationMethod) -> (String, String, Diagram) {
    match method {
        CalibrationMethod::Layout(Arrangement::Ring) => (
            t!("Mocap.Method.Ring").to_string(),
            t!("Mocap.Method.RingHelp").to_string(),
            Diagram::Ring,
        ),
        CalibrationMethod::Layout(Arrangement::Arc) => (
            t!("Mocap.Method.Arc").to_string(),
            t!("Mocap.Method.ArcHelp").to_string(),
            Diagram::Arc,
        ),
        CalibrationMethod::Layout(Arrangement::Line) => (
            t!("Mocap.Method.Line").to_string(),
            t!("Mocap.Method.LineHelp").to_string(),
            Diagram::Line,
        ),
        CalibrationMethod::Wand => (
            t!("Mocap.Method.Light").to_string(),
            t!("Mocap.Method.LightHelp").to_string(),
            Diagram::Wand,
        ),
        CalibrationMethod::Body => (
            t!("Mocap.Method.Movement").to_string(),
            t!("Mocap.Method.MovementHelp").to_string(),
            Diagram::Body,
        ),
    }
}

fn method_picker(
    model: &Entity<SessionModel>,
    current: CalibrationMethod,
    locked: bool,
) -> impl IntoElement {
    let choose = |id: &'static str, method: CalibrationMethod| {
        let handle = model.clone();
        Button::new(id)
            .label(describe(method).0)
            .small()
            .ghost()
            .selected(method == current)
            .disabled(locked)
            .on_click(move |_, _, cx| {
                handle.update(cx, |m, cx| {
                    m.set_calibration_method(method);
                    cx.notify();
                });
            })
    };
    h_flex()
        .gap_1()
        .flex_wrap()
        .child(choose(
            "m-ring",
            CalibrationMethod::Layout(Arrangement::Ring),
        ))
        .child(choose("m-arc", CalibrationMethod::Layout(Arrangement::Arc)))
        .child(choose(
            "m-line",
            CalibrationMethod::Layout(Arrangement::Line),
        ))
        .child(choose("m-wand", CalibrationMethod::Wand))
        .child(choose("m-body", CalibrationMethod::Body))
}

fn number(
    model: &Entity<SessionModel>,
    name: String,
    value: String,
    id: &'static str,
    step: (f64, f64, f64),
    cx: &App,
) -> impl IntoElement {
    let nudge = |suffix: &'static str, label: &'static str, sign: f64| {
        let handle = model.clone();
        Button::new(SharedString::from(format!("{id}{suffix}")))
            .label(label)
            .ghost()
            .xsmall()
            .on_click(move |_, _, cx| {
                handle.update(cx, |m, cx| {
                    m.adjust_layout(step.0 * sign, step.1 * sign, step.2 * sign);
                    cx.notify();
                });
            })
    };
    h_flex()
        .gap_1()
        .items_center()
        .text_xs()
        .child(
            div()
                .w(px(96.))
                .flex_shrink_0()
                .truncate()
                .text_color(cx.theme().muted_foreground)
                .child(name),
        )
        .child(nudge("-", "-", -1.0))
        .child(
            div()
                .w(px(56.))
                .flex_shrink_0()
                .whitespace_nowrap()
                .text_center()
                .child(value),
        )
        .child(nudge("+", "+", 1.0))
}

/// The capture crate's steps, in the interface language.
fn step_name(step: Step) -> String {
    match step {
        Step::Neutral => t!("Mocap.Step.Neutral").to_string(),
        Step::RaiseLeftHand => t!("Mocap.Step.RaiseLeftHand").to_string(),
        Step::RaiseRightHand => t!("Mocap.Step.RaiseRightHand").to_string(),
        Step::ArmsOut => t!("Mocap.Step.ArmsOut").to_string(),
        Step::SwingArms => t!("Mocap.Step.SwingArms").to_string(),
        Step::WalkInPlace => t!("Mocap.Step.WalkInPlace").to_string(),
        Step::JogInPlace => t!("Mocap.Step.JogInPlace").to_string(),
        Step::TurnAround => t!("Mocap.Step.TurnAround").to_string(),
    }
}

fn step_instruction(step: Step) -> String {
    match step {
        Step::Neutral => t!("Mocap.Instruction.Neutral").to_string(),
        Step::RaiseLeftHand => t!("Mocap.Instruction.RaiseLeftHand").to_string(),
        Step::RaiseRightHand => t!("Mocap.Instruction.RaiseRightHand").to_string(),
        Step::ArmsOut => t!("Mocap.Instruction.ArmsOut").to_string(),
        Step::SwingArms => t!("Mocap.Instruction.SwingArms").to_string(),
        Step::WalkInPlace => t!("Mocap.Instruction.WalkInPlace").to_string(),
        Step::JogInPlace => t!("Mocap.Instruction.JogInPlace").to_string(),
        Step::TurnAround => t!("Mocap.Instruction.TurnAround").to_string(),
    }
}

/// The name of a calibration check, in the interface language (the solver's
/// own names are English).
fn check_name(name: &str) -> String {
    match name {
        "Reprojection" => t!("Mocap.Check.Reprojection").to_string(),
        "Lens" => t!("Mocap.Check.Lens").to_string(),
        "Coverage" => t!("Mocap.Check.Coverage").to_string(),
        "Arm span matches the body" => t!("Mocap.Check.ArmSpan").to_string(),
        other => other.to_string(),
    }
}

fn checklist(model: &SessionModel, cx: &App) -> impl IntoElement {
    let theme = cx.theme();
    let guide = &model.calib.guide;
    let done = guide.completed();
    let current = guide.current();
    v_flex().gap_0p5().children(Step::ALL.iter().map(|step| {
        let (mark, color) = if done.contains(step) {
            (t!("Mocap.Guide.Done").to_string(), theme.success)
        } else if Some(*step) == current {
            (t!("Mocap.Guide.Now").to_string(), theme.accent)
        } else {
            (String::new(), theme.muted_foreground)
        };
        h_flex()
            .gap_2()
            .text_xs()
            .text_color(color)
            .child(div().w(px(30.)).flex_shrink_0().child(mark))
            .child(div().flex_1().min_w_0().truncate().child(step_name(*step)))
    }))
}

fn guiding(model: &Entity<SessionModel>, cx: &App) -> Div {
    let theme = cx.theme();
    let m = model.read(cx);
    let (text, progress, detected) = match m.calib.guide.state() {
        GuideState::Step {
            step,
            progress,
            detected,
        } => (step_instruction(step), progress, detected),
        GuideState::Finished => (
            t!("Mocap.Guide.Finished").to_string(),
            (m.calib.collected as f32 / SAMPLES_TARGET as f32).min(1.0),
            true,
        ),
    };
    let ready = m.calib.collected >= MIN_SAMPLES;
    let hint = match m.calib.guide.hint() {
        "" if detected => t!("Mocap.Guide.GotIt").to_string(),
        "" => t!("Mocap.Guide.Waiting").to_string(),
        hint => hint.to_owned(),
    };
    section(t!("Mocap.Section.Guided").to_string(), cx)
        .child(
            div()
                .text_sm()
                .font_weight(FontWeight::SEMIBOLD)
                .child(text),
        )
        .child(div().h(px(6.)).w_full().bg(theme.border).child(
            div().h_full().w(relative(progress)).bg(if detected {
                theme.success
            } else {
                theme.accent
            }),
        ))
        .child(
            div()
                .text_xs()
                .text_color(if detected {
                    theme.success
                } else {
                    theme.muted_foreground
                })
                .child(hint),
        )
        .child(checklist(m, cx))
        .child(note(
            t!(
                "Mocap.Guide.Samples",
                count = m.calib.collected,
                target = SAMPLES_TARGET,
                min = MIN_SAMPLES
            )
            .to_string(),
            cx,
        ))
        .child(
            h_flex()
                .gap_1()
                .child(
                    action(
                        model,
                        "calib-skip",
                        t!("Mocap.Button.SkipStep").to_string(),
                        SessionModel::skip_calibration_step,
                    )
                    .ghost(),
                )
                .when(ready, |row| {
                    row.child(action(
                        model,
                        "calib-solve",
                        t!("Mocap.Button.SolveNow").to_string(),
                        SessionModel::solve_camera_calibration,
                    ))
                })
                .child(
                    action(
                        model,
                        "calib-cancel",
                        t!("Mocap.Button.Cancel").to_string(),
                        SessionModel::cancel_camera_calibration,
                    )
                    .ghost(),
                ),
        )
}

/// Collecting the light: what each camera has seen, and how much of its image the light has covered.
fn wand_guiding(model: &Entity<SessionModel>, cx: &App) -> Div {
    let theme = cx.theme();
    let m = model.read(cx);
    let progress = (m.calib.collected as f32 / mocap_capture::WAND_SAMPLES_TARGET as f32).min(1.0);
    let ready = m.calib.collected >= mocap_capture::WAND_MIN_SAMPLES;
    let rows: Vec<Div> = m
        .calib
        .wand_progress()
        .into_iter()
        .map(|(id, seen, coverage, status)| {
            let color = if coverage >= 0.5 {
                theme.success
            } else {
                theme.warning
            };
            let status_color = if status == "seeing the light" {
                theme.success
            } else {
                theme.muted_foreground
            };
            v_flex()
                .gap_0p5()
                .child(
                    h_flex()
                        .gap_2()
                        .text_xs()
                        .child(div().flex_1().min_w_0().truncate().child(id))
                        .child(
                            div()
                                .flex_shrink_0()
                                .child(t!("Mocap.Wand.Moments", count = seen).to_string()),
                        )
                        .child(
                            div().flex_shrink_0().text_color(color).child(
                                t!(
                                    "Mocap.Wand.OfImage",
                                    percent = format!("{:.0}", coverage * 100.0)
                                )
                                .to_string(),
                            ),
                        ),
                )
                .child(
                    div()
                        .text_xs()
                        .text_color(status_color)
                        .child(wand_status(status)),
                )
        })
        .collect();
    section(t!("Mocap.Section.Wave").to_string(), cx)
        .child(
            div()
                .text_sm()
                .font_weight(FontWeight::SEMIBOLD)
                .child(t!("Mocap.Wand.Instructions").to_string()),
        )
        .child(
            div()
                .h(px(6.))
                .w_full()
                .bg(theme.border)
                .child(div().h_full().w(relative(progress)).bg(theme.accent)),
        )
        .child(note(
            t!(
                "Mocap.Wand.Progress",
                count = m.calib.collected,
                target = mocap_capture::WAND_SAMPLES_TARGET,
                min = mocap_capture::WAND_MIN_SAMPLES
            )
            .to_string(),
            cx,
        ))
        .children(rows)
        .child(note(t!("Mocap.Wand.Hint").to_string(), cx))
        .child(
            h_flex()
                .gap_1()
                .when(ready, |row| {
                    row.child(
                        action(
                            model,
                            "wand-solve",
                            t!("Mocap.Button.SolveNow").to_string(),
                            SessionModel::solve_wand_calibration,
                        )
                        .primary(),
                    )
                })
                .child(
                    action(
                        model,
                        "calib-cancel",
                        t!("Mocap.Button.Cancel").to_string(),
                        SessionModel::cancel_camera_calibration,
                    )
                    .ghost(),
                ),
        )
}

fn result(model: &Entity<SessionModel>, cx: &App) -> Div {
    let theme = cx.theme();
    let m = model.read(cx);
    let checks = m.calib.checks.iter().map(|check| {
        let (mark, color) = if check.passed {
            (t!("Mocap.Check.Pass").to_string(), theme.success)
        } else {
            (t!("Mocap.Check.Fail").to_string(), theme.danger)
        };
        h_flex()
            .gap_2()
            .items_start()
            .text_xs()
            .child(
                div()
                    .w(px(32.))
                    .flex_shrink_0()
                    .text_color(color)
                    .child(mark),
            )
            .child(div().flex_1().min_w_0().child(format!(
                "{}: {}",
                check_name(check.name),
                check.detail
            )))
    });
    section(t!("Mocap.Section.Result").to_string(), cx)
        .child(
            div()
                .text_sm()
                .font_weight(FontWeight::SEMIBOLD)
                .text_color(theme.success)
                .child(m.calibration_summary().unwrap_or_default()),
        )
        .when_some(m.camera_rig.as_ref(), |col, rig| {
            let per_camera: Vec<String> = rig
                .cameras
                .iter()
                .zip(&rig.per_camera_rms)
                .map(|(c, r)| format!("{} {:.1}px", c.id, r))
                .collect();
            let detail = if rig.samples == 0 {
                t!(
                    "Mocap.Result.Cameras",
                    count = rig.cameras.len(),
                    spread = format!("{:.0}", rig.parallax_deg)
                )
                .to_string()
            } else {
                t!(
                    "Mocap.Result.Samples",
                    count = rig.samples,
                    spread = format!("{:.0}", rig.parallax_deg),
                    cameras = per_camera.join(", ")
                )
                .to_string()
            };
            col.child(note(detail, cx))
                .children(rig.notes.iter().map(|n| note(*n, cx)))
        })
        .children(checks)
        .child(
            h_flex().gap_1().child(
                action(
                    model,
                    "calib-redo",
                    t!("Mocap.Button.ChangeSetup").to_string(),
                    SessionModel::forget_to_setup,
                )
                .ghost(),
            ),
        )
}

impl SetupPanel {
    fn cameras_section(&self, cx: &App) -> Div {
        let theme = cx.theme();
        let m = self.model.read(cx);
        let wand = m.calib.method == CalibrationMethod::Wand;
        let ready = if wand {
            m.video_camera_count()
        } else {
            m.tracked_camera_count()
        };
        let (text, color) = match ready {
            0 if wand => (t!("Mocap.Ready.NoneRunning").to_string(), theme.warning),
            0 => (t!("Mocap.Ready.NoneTracking").to_string(), theme.warning),
            1 if wand => (t!("Mocap.Ready.OneRunning").to_string(), theme.warning),
            1 => (t!("Mocap.Ready.OneTracking").to_string(), theme.warning),
            n if wand => (
                t!("Mocap.Ready.ManyRunning", count = n).to_string(),
                theme.success,
            ),
            n => (
                t!("Mocap.Ready.ManyTracking", count = n).to_string(),
                theme.success,
            ),
        };
        section(t!("Mocap.Section.Cameras").to_string(), cx)
            .child(div().text_xs().text_color(color).child(text))
    }

    fn method_section(&self, cx: &mut Context<Self>) -> Div {
        let (current, locked, failure) = {
            let m = self.model.read(cx);
            let locked = matches!(
                m.calib.phase,
                CalibrationPhase::Guiding | CalibrationPhase::Solving
            );
            let failure = match &m.calib.phase {
                CalibrationPhase::Failed(reason) => Some(reason.clone()),
                _ => None,
            };
            (m.calib.method, locked, failure)
        };
        let (_, text, diagram) = describe(current);
        let theme = cx.theme().clone();
        section(t!("Mocap.Section.Method").to_string(), cx)
            .child(method_picker(&self.model, current, locked))
            .when_some(diagram.image(), |col, image| {
                col.child(picture(&self.model, diagram, image))
            })
            .child(note(text, cx))
            .when_some(failure, |col, reason| {
                col.child(div().text_xs().text_color(theme.danger).child(reason))
            })
    }

    fn layout_section(&self, cx: &mut Context<Self>) -> Div {
        let (distance, height, fov) = {
            let m = self.model.read(cx);
            (m.calib.distance, m.calib.height, m.calib.hfov_deg)
        };
        let weak = cx.entity().downgrade();
        let space = Diagram::Space.image().filter(|_| self.show_space);
        section(t!("Mocap.Section.Distances").to_string(), cx)
            .child(number(
                &self.model,
                t!("Mocap.Layout.Distance").to_string(),
                format!("{distance:.1} m"),
                "d",
                (0.25, 0.0, 0.0),
                cx,
            ))
            .child(number(
                &self.model,
                t!("Mocap.Layout.LensHeight").to_string(),
                format!("{height:.2} m"),
                "h",
                (0.0, 0.1, 0.0),
                cx,
            ))
            .child(number(
                &self.model,
                t!("Mocap.Layout.Fov").to_string(),
                format!("{fov:.0} deg"),
                "f",
                (0.0, 0.0, 5.0),
                cx,
            ))
            .child(
                Button::new("space-toggle")
                    .label(if self.show_space {
                        t!("Mocap.Layout.HideSpace").to_string()
                    } else {
                        t!("Mocap.Layout.ShowSpace").to_string()
                    })
                    .ghost()
                    .xsmall()
                    .on_click(move |_, _, cx| {
                        weak.update(cx, |this, cx| {
                            this.show_space = !this.show_space;
                            cx.notify();
                        })
                        .ok();
                    }),
            )
            .when_some(space, |col, image| {
                col.child(picture(&self.model, Diagram::Space, image))
            })
    }

    /// The one measurement the light method needs: how far apart two cameras are, which sets the size of the space.
    fn size_section(&self, cx: &App) -> Div {
        let m = self.model.read(cx);
        let nudge = |id: &'static str, label: &'static str, delta: f64| {
            let handle = self.model.clone();
            Button::new(id)
                .label(label)
                .ghost()
                .xsmall()
                .on_click(move |_, _, cx| {
                    handle.update(cx, |m, cx| {
                        m.adjust_wand_distance(delta);
                        cx.notify();
                    });
                })
        };
        section(t!("Mocap.Section.Size").to_string(), cx)
            .child(note(t!("Mocap.Size.Help").to_string(), cx))
            .child(
                h_flex()
                    .gap_1()
                    .items_center()
                    .text_xs()
                    .child(
                        div()
                            .w(px(96.))
                            .flex_shrink_0()
                            .text_color(cx.theme().muted_foreground)
                            .child(t!("Mocap.Size.OneToTwo").to_string()),
                    )
                    .child(nudge("wd-", "-", -0.1))
                    .child(
                        div()
                            .w(px(56.))
                            .flex_shrink_0()
                            .whitespace_nowrap()
                            .text_center()
                            .child(format!("{:.2} m", m.calib.wand_distance)),
                    )
                    .child(nudge("wd+", "+", 0.1)),
            )
    }

    fn start_section(&self, cx: &App) -> Div {
        let layout = matches!(
            self.model.read(cx).calib.method,
            CalibrationMethod::Layout(_)
        );
        let wand = self.model.read(cx).calib.method == CalibrationMethod::Wand;
        let step = if layout {
            t!("Mocap.Section.Place").to_string()
        } else if wand {
            t!("Mocap.Section.WaveStep").to_string()
        } else {
            t!("Mocap.Section.Calibrate").to_string()
        };
        section(step, cx)
            .child(note(t!("Mocap.Start.Order").to_string(), cx))
            .child(h_flex().gap_1().child(if layout {
                action(
                    &self.model,
                    "calib-apply",
                    t!("Mocap.Button.PlaceCameras").to_string(),
                    SessionModel::apply_camera_layout,
                )
                .primary()
            } else if wand {
                action(
                    &self.model,
                    "calib-wand",
                    t!("Mocap.Button.StartWaving").to_string(),
                    SessionModel::start_wand_calibration,
                )
                .primary()
            } else {
                action(
                    &self.model,
                    "calib-start",
                    t!("Mocap.Button.StartGuided").to_string(),
                    SessionModel::start_camera_calibration,
                )
                .primary()
            }))
    }

    /// The sources' clocks: each is offset by how late it stamps its frames, found from how they moved.
    fn clocks_section(&self, cx: &App) -> Div {
        let theme = cx.theme();
        let m = self.model.read(cx);
        let rows: Vec<Div> = m
            .sources
            .iter()
            .filter(|s| s.has_poses() && s.running())
            .map(|s| {
                let id = s.descriptor.id.as_str();
                let estimate = m
                    .sync_report
                    .iter()
                    .find(|(i, _)| i == id)
                    .and_then(|(_, e)| *e);
                let text = match estimate {
                    _ if m.clock_offset(id) != 0.0 => {
                        format!("{:+.0} ms", m.clock_offset(id) * 1000.0)
                    }
                    Some(_) => t!("Mocap.Clocks.NoMatch").to_string(),
                    None if m.sync_report.is_empty() => t!("Mocap.Clocks.NotAligned").to_string(),
                    None => t!("Mocap.Clocks.NoMovement").to_string(),
                };
                h_flex()
                    .gap_2()
                    .text_xs()
                    .child(
                        div()
                            .flex_1()
                            .min_w_0()
                            .truncate()
                            .child(s.descriptor.label.clone()),
                    )
                    .child(
                        div()
                            .flex_shrink_0()
                            .text_color(theme.muted_foreground)
                            .child(text),
                    )
            })
            .collect();
        section(t!("Mocap.Section.Clocks").to_string(), cx)
            .child(note(t!("Mocap.Clocks.Help").to_string(), cx))
            .children(rows)
            .child(
                h_flex()
                    .gap_1()
                    .child(
                        action(
                            &self.model,
                            "clock-align",
                            t!("Mocap.Button.AlignClocks").to_string(),
                            SessionModel::align_clocks,
                        )
                        .ghost(),
                    )
                    .child(
                        action(
                            &self.model,
                            "clock-reset",
                            t!("Mocap.Button.Reset").to_string(),
                            SessionModel::reset_clocks,
                        )
                        .ghost(),
                    ),
            )
    }

    fn pose_section(&self, cx: &App) -> Div {
        let m = self.model.read(cx);
        let state = match (&m.calibration, m.calibration.as_ref().map(|c| c.scale)) {
            (Some(_), Some(scale)) => {
                t!("Mocap.Neutral.Taken", scale = format!("{scale:.3}")).to_string()
            }
            _ => t!("Mocap.Neutral.None").to_string(),
        };
        section(t!("Mocap.Section.Neutral").to_string(), cx)
            .child(note(state, cx))
            .child(note(t!("Mocap.Neutral.Help").to_string(), cx))
            .child(
                h_flex()
                    .gap_1()
                    .child(
                        action(
                            &self.model,
                            "pose-take",
                            t!("Mocap.Button.TakeTPose").to_string(),
                            SessionModel::calibrate,
                        )
                        .ghost(),
                    )
                    .child(
                        action(
                            &self.model,
                            "pose-clear",
                            t!("Mocap.Inspector.Clear").to_string(),
                            SessionModel::clear_calibration,
                        )
                        .ghost(),
                    ),
            )
    }
}

impl EventEmitter<PanelEvent> for SetupPanel {}

impl Focusable for SetupPanel {
    fn focus_handle(&self, _cx: &App) -> FocusHandle {
        self.focus_handle.clone()
    }
}

impl Panel for SetupPanel {
    fn panel_name(&self) -> &'static str {
        "mocap-setup"
    }

    fn title(&self, _window: &Window, _cx: &App) -> AnyElement {
        div()
            .text_sm()
            .child(t!("Mocap.Panel.Setup").to_string())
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

impl Render for SetupPanel {
    fn render(&mut self, _window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let (phase, calibrated, layout, method) = {
            let m = self.model.read(cx);
            (
                m.calib.phase.clone(),
                m.camera_rig.is_some(),
                matches!(m.calib.method, CalibrationMethod::Layout(_)),
                m.calib.method,
            )
        };
        let column = v_flex()
            .id("mocap-setup-scroll")
            .size_full()
            .overflow_x_hidden()
            .overflow_y_scroll()
            .bg(cx.theme().background)
            .child(self.cameras_section(cx));
        let column = match phase {
            CalibrationPhase::Guiding if method == CalibrationMethod::Wand => {
                column.child(wand_guiding(&self.model, cx))
            }
            CalibrationPhase::Guiding => column.child(guiding(&self.model, cx)),
            CalibrationPhase::Solving => column.child(
                section(t!("Mocap.Section.Calibrating").to_string(), cx)
                    .child(note(t!("Mocap.Guide.Solving").to_string(), cx)),
            ),
            CalibrationPhase::Done => column.child(result(&self.model, cx)),
            CalibrationPhase::Idle if calibrated => column.child(result(&self.model, cx)),
            _ => {
                let column = column.child(self.method_section(cx));
                let column = if layout {
                    column.child(self.layout_section(cx))
                } else if method == CalibrationMethod::Wand {
                    column.child(self.size_section(cx))
                } else {
                    column
                };
                column.child(self.start_section(cx))
            }
        };
        column
            .child(self.clocks_section(cx))
            .child(self.pose_section(cx))
    }
}

/// The wand tracker's fixed English status, in the current language.
fn wand_status(status: &str) -> String {
    let key = match status {
        "learning the picture" => "Mocap.Wand.Status.Learning",
        "no new bright point: wave the light in view" => "Mocap.Wand.Status.NoPoint",
        "too much light changed: keep the room steady, only the light should move" => {
            "Mocap.Wand.Status.TooMuch"
        }
        "more than one bright point is moving: cover the others" => "Mocap.Wand.Status.Several",
        "the bright point is too dim" => "Mocap.Wand.Status.TooDim",
        "seeing the light" => "Mocap.Wand.Status.Seeing",
        other => return other.to_owned(),
    };
    t!(key).into_owned()
}
