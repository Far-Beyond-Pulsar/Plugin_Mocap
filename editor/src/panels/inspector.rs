//! The inspector: the take, the selected channel and the live filter (calibration is in Setup).

use crate::model::SessionModel;
use gpui::prelude::*;
use gpui::*;
use mocap_capture::FilterSettings;
use rust_i18n::t;
use ui::button::{Button, ButtonVariants as _};
use ui::dock::{Panel, PanelEvent};
use ui::{h_flex, v_flex, ActiveTheme, Selectable as _, Sizable as _};

/// Read-only facts and the live filter's controls.
pub struct InspectorPanel {
    model: Entity<SessionModel>,
    focus_handle: FocusHandle,
}

impl InspectorPanel {
    pub fn new(model: Entity<SessionModel>, cx: &mut Context<Self>) -> Self {
        cx.observe(&model, |_, _, cx| cx.notify()).detach();
        Self {
            model,
            focus_handle: cx.focus_handle(),
        }
    }

    fn section(title: String, cx: &App) -> Div {
        v_flex()
            .p_2()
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

    fn fact(label: String, value: impl Into<SharedString>, cx: &App) -> impl IntoElement {
        h_flex()
            .justify_between()
            .text_xs()
            .child(div().text_color(cx.theme().muted_foreground).child(label))
            .child(div().truncate().child(value.into()))
    }

    fn take_section(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let model = self.model.read(cx);
        let section = Self::section(t!("Mocap.Inspector.Take").to_string(), cx);
        let Some(take) = &model.take else {
            return section.child(div().text_xs().child(if model.loading {
                t!("Mocap.Inspector.Loading").to_string()
            } else {
                t!("Mocap.Inspector.NoTake").to_string()
            }));
        };
        let meta = &take.meta;
        section
            .child(Self::fact(
                t!("Mocap.Inspector.Name").to_string(),
                meta.name.clone(),
                cx,
            ))
            .child(Self::fact(
                t!("Mocap.Inspector.Frames").to_string(),
                take.frame_count().to_string(),
                cx,
            ))
            .child(Self::fact(
                t!("Mocap.Inspector.Rate").to_string(),
                format!("{:.3} fps", meta.fps()),
                cx,
            ))
            .child(Self::fact(
                t!("Mocap.Inspector.Length").to_string(),
                format!("{:.2} s", take.duration()),
                cx,
            ))
            .child(Self::fact(
                t!("Mocap.Inspector.Markers").to_string(),
                take.markers.len().to_string(),
                cx,
            ))
            .child(Self::fact(
                t!("Mocap.Inspector.Sources").to_string(),
                meta.sources
                    .iter()
                    .map(|s| s.label.as_str())
                    .collect::<Vec<_>>()
                    .join(", "),
                cx,
            ))
            .child(Self::fact(
                t!("Mocap.Inspector.Rig").to_string(),
                t!(
                    "Mocap.Inspector.RigValue",
                    name = take.rig.name,
                    joints = take.rig.joints.len(),
                    channels = take.rig.channels.len()
                )
                .to_string(),
                cx,
            ))
            .child(
                Button::new("make-animation")
                    .label(t!("Mocap.Inspector.MakeAnimation").to_string())
                    .tooltip(t!("Mocap.Inspector.MakeAnimationHint").to_string())
                    .small()
                    .loading(model.making_animation)
                    .on_click(cx.listener(|this, _, _, cx| {
                        this.model.update(cx, |model, cx| {
                            model.make_animation();
                            cx.notify();
                        });
                    })),
            )
    }

    fn channel_section(&self, cx: &App) -> impl IntoElement {
        let model = self.model.read(cx);
        let section = Self::section(t!("Mocap.Inspector.Channel").to_string(), cx);
        let (Some(take), Some(channel)) = (&model.take, model.selected_channel) else {
            return section.child(
                div()
                    .text_xs()
                    .child(t!("Mocap.Inspector.SelectChannel").to_string()),
            );
        };
        let Some(desc) = take.rig.channels.get(channel) else {
            return section;
        };
        let at = take.rig.column_offsets()[channel];
        let (mut gaps, frames) = (0usize, take.frame_count());
        for value in &take.columns[at] {
            gaps += usize::from(!value.is_finite());
        }
        section
            .child(Self::fact(
                t!("Mocap.Inspector.Name").to_string(),
                desc.name.clone(),
                cx,
            ))
            .child(Self::fact(
                t!("Mocap.Inspector.Kind").to_string(),
                format!("{:?}", desc.kind),
                cx,
            ))
            .child(Self::fact(
                t!("Mocap.Inspector.Storage").to_string(),
                format!("{:?}", desc.quantisation),
                cx,
            ))
            .child(Self::fact(
                t!("Mocap.Inspector.Gaps").to_string(),
                t!("Mocap.Inspector.GapsValue", gaps = gaps, frames = frames).to_string(),
                cx,
            ))
    }

    fn filter_section(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let filter = self.model.read(cx).filter;
        let nudge = |id: &'static str,
                     label: &'static str,
                     change: fn(FilterSettings) -> FilterSettings| {
            Button::new(id)
                .label(label)
                .ghost()
                .small()
                .on_click(cx.listener(move |this, _, _, cx| {
                    this.model.update(cx, |m, cx| {
                        let next = change(m.filter);
                        m.set_filter(next);
                        cx.notify();
                    });
                }))
        };
        Self::section(t!("Mocap.Inspector.LiveFilter").to_string(), cx)
            .child(
                h_flex().gap_1().child(
                    Button::new("filter-enabled")
                        .label(if filter.enabled {
                            t!("Mocap.Inspector.Enabled").to_string()
                        } else {
                            t!("Mocap.Inspector.Off").to_string()
                        })
                        .ghost()
                        .small()
                        .selected(filter.enabled)
                        .on_click(cx.listener(|this, _, _, cx| {
                            this.model.update(cx, |m, cx| {
                                let next = FilterSettings {
                                    enabled: !m.filter.enabled,
                                    ..m.filter
                                };
                                m.set_filter(next);
                                cx.notify();
                            });
                        })),
                ),
            )
            .child(
                h_flex()
                    .gap_1()
                    .items_center()
                    .text_xs()
                    .child(
                        div().w(px(96.)).child(
                            t!(
                                "Mocap.Inspector.Smoothing",
                                value = format!("{:.2}", filter.min_cutoff)
                            )
                            .to_string(),
                        ),
                    )
                    .child(nudge("cutoff-down", "-", |f| FilterSettings {
                        min_cutoff: (f.min_cutoff / 1.25).max(0.05),
                        ..f
                    }))
                    .child(nudge("cutoff-up", "+", |f| FilterSettings {
                        min_cutoff: (f.min_cutoff * 1.25).min(30.0),
                        ..f
                    })),
            )
            .child(
                h_flex()
                    .gap_1()
                    .items_center()
                    .text_xs()
                    .child(
                        div().w(px(96.)).child(
                            t!(
                                "Mocap.Inspector.Response",
                                value = format!("{:.2}", filter.beta)
                            )
                            .to_string(),
                        ),
                    )
                    .child(nudge("beta-down", "-", |f| FilterSettings {
                        beta: (f.beta / 1.5).max(0.001),
                        ..f
                    }))
                    .child(nudge("beta-up", "+", |f| FilterSettings {
                        beta: (f.beta * 1.5).min(20.0),
                        ..f
                    })),
            )
            .child(
                div()
                    .text_xs()
                    .text_color(cx.theme().muted_foreground)
                    .child(t!("Mocap.Inspector.FilterHelp").to_string()),
            )
    }

    fn calibration_section(&self, cx: &mut Context<Self>) -> impl IntoElement {
        let calibrated = self.model.read(cx).calibration.is_some();
        let scale = self.model.read(cx).calibration.as_ref().map(|c| c.scale);
        Self::section(t!("Mocap.Inspector.Calibration").to_string(), cx)
            .child(Self::fact(
                t!("Mocap.Inspector.State").to_string(),
                if calibrated {
                    t!("Mocap.Inspector.Calibrated").to_string()
                } else {
                    t!("Mocap.Inspector.Uncalibrated").to_string()
                },
                cx,
            ))
            .when_some(scale, |s, scale| {
                s.child(Self::fact(
                    t!("Mocap.Inspector.HeightScale").to_string(),
                    format!("{scale:.3}"),
                    cx,
                ))
            })
            .child(
                h_flex()
                    .gap_1()
                    .child(
                        Button::new("calibrate-now")
                            .label(t!("Mocap.Inspector.CalibrateTPose").to_string())
                            .ghost()
                            .small()
                            .on_click(cx.listener(|this, _, _, cx| {
                                this.model.update(cx, |m, cx| {
                                    m.calibrate();
                                    cx.notify();
                                });
                            })),
                    )
                    .child(
                        Button::new("calibrate-clear")
                            .label(t!("Mocap.Inspector.Clear").to_string())
                            .ghost()
                            .small()
                            .on_click(cx.listener(|this, _, _, cx| {
                                this.model.update(cx, |m, cx| {
                                    m.clear_calibration();
                                    cx.notify();
                                });
                            })),
                    ),
            )
    }
}

impl EventEmitter<PanelEvent> for InspectorPanel {}

impl Focusable for InspectorPanel {
    fn focus_handle(&self, _cx: &App) -> FocusHandle {
        self.focus_handle.clone()
    }
}

impl Panel for InspectorPanel {
    fn panel_name(&self) -> &'static str {
        "mocap-inspector"
    }

    fn title(&self, _window: &Window, _cx: &App) -> AnyElement {
        div()
            .text_sm()
            .child(t!("Mocap.Panel.Inspector").to_string())
            .into_any_element()
    }

    fn dump(&self, _cx: &App) -> ui::dock::PanelState {
        ui::dock::PanelState {
            panel_name: self.panel_name().to_string(),
            ..Default::default()
        }
    }
}

impl Render for InspectorPanel {
    fn render(&mut self, _window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        v_flex()
            .size_full()
            .overflow_y_hidden()
            .bg(cx.theme().background)
            .child(self.take_section(cx))
            .child(self.channel_section(cx))
            .child(self.filter_section(cx))
            .child(self.calibration_section(cx))
    }
}
