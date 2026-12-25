//! The scene panel's character: a skinned humanoid, posed from the fused subject and drawn on a
//! WGPU surface under the panel's overlay (cameras, sensors, floor).

use crate::character_view::{CharacterRenderer, View};
use gpui::*;
use mocap_capture::{Character, SceneFigure};
use std::sync::Arc;

/// The surface's pixel format (the window compositor's, not sRGB).
const SURFACE_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Bgra8Unorm;

/// The surface, the character and its GPU resources.
#[derive(Default)]
pub struct SceneMesh {
    surface: Option<WgpuSurfaceHandle>,
    renderer: Option<CharacterRenderer>,
    /// Whose geometry `renderer` has.
    character: Option<Arc<Character>>,
}

impl SceneMesh {
    fn ensure_surface(&mut self, window: &mut Window) {
        if self
            .surface
            .as_ref()
            .is_some_and(WgpuSurfaceHandle::is_device_lost)
        {
            self.surface = None;
            self.renderer = None;
        }
        if self.surface.is_some() {
            return;
        }
        let size = window.bounds().size;
        let (w, h) = (
            (size.width.to_f64() as u32).max(64),
            (size.height.to_f64() as u32).max(64),
        );
        self.surface = window
            .create_wgpu_surface(w, h, SURFACE_FORMAT)
            .filter(|s| !s.is_device_lost());
    }

    /// Draws the figure (if it can be posed) over `background` and returns the surface's element; the bool says whether
    /// a character was drawn (so the overlay can leave out its stick figure).
    pub fn element(
        &mut self,
        window: &mut Window,
        view: &View,
        background: [f64; 3],
        character: Option<Arc<Character>>,
        figure: Option<&SceneFigure>,
    ) -> (AnyElement, bool) {
        self.ensure_surface(window);
        let same = match (&self.character, &character) {
            (Some(shown), Some(character)) => Arc::ptr_eq(shown, character),
            (shown, character) => shown.is_none() && character.is_none(),
        };
        if !same {
            self.character = character;
            self.renderer = None;
        }
        let mut drawn = false;
        if let (Some(surface), Some(character)) = (&self.surface, &self.character) {
            let busy = window.is_window_resizing()
                || surface.is_resize_pending()
                || surface.has_unconsumed_frame();
            if !busy {
                if let Some(_submit) = surface.try_submit_guard() {
                    let (device, queue) = (surface.device(), surface.queue());
                    if self.renderer.is_none() {
                        self.renderer =
                            CharacterRenderer::new(device, queue, surface.format(), character);
                    }
                    let pose = figure.and_then(|figure| character.pose(&figure.body()));
                    if let (Some(renderer), Some((target, size))) =
                        (self.renderer.as_mut(), surface.back_view_with_size())
                    {
                        let submission = renderer.draw(
                            device,
                            queue,
                            (&target, size),
                            view,
                            background,
                            pose.as_deref(),
                        );
                        drawn = pose.is_some();
                        drop(target);
                        surface.present_synced_silent(submission);
                    }
                }
            } else {
                // A frame is in flight: the overlay keeps its figure out of the way only if the mesh is what is showing.
                drawn = figure.is_some_and(|figure| character.pose(&figure.body()).is_some());
            }
        }
        let element = match &self.surface {
            Some(handle) => wgpu_surface(handle.clone())
                .defer_resize_until_mouse_up(true)
                .size_full()
                .into_any_element(),
            None => div().size_full().into_any_element(),
        };
        (element, drawn)
    }
}
