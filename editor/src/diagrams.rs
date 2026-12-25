//! The setup illustrations shown beside each calibration method: rendered scenes of a room with
//! a mannequin, the cameras and their fields of view, and the distances that matter. They are
//! PNGs embedded in the plugin (`assets/*.png`), made by `tools/render_setups.py` (Blender), and
//! decoded once, in a task.

use gpui::RenderImage;
use rust_i18n::t;
use std::sync::{Arc, OnceLock};

/// An illustration of a camera setup.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Diagram {
    Ring,
    Arc,
    Line,
    Body,
    /// The space to keep clear around the subject.
    Space,
    /// Waving a light through the shared space.
    Wand,
}

impl Diagram {
    const ALL: [Diagram; 6] = [
        Diagram::Ring,
        Diagram::Arc,
        Diagram::Line,
        Diagram::Body,
        Diagram::Space,
        Diagram::Wand,
    ];

    fn png(self) -> &'static [u8] {
        match self {
            Diagram::Ring => include_bytes!("../assets/ring.png"),
            Diagram::Arc => include_bytes!("../assets/arc.png"),
            Diagram::Line => include_bytes!("../assets/line.png"),
            Diagram::Body => include_bytes!("../assets/body.png"),
            Diagram::Space => include_bytes!("../assets/space.png"),
            Diagram::Wand => include_bytes!("../assets/wand.png"),
        }
    }

    /// What the picture shows, for the title of its enlarged view.
    pub fn title(self) -> String {
        match self {
            Diagram::Ring => t!("Mocap.Diagram.Ring").to_string(),
            Diagram::Arc => t!("Mocap.Diagram.Arc").to_string(),
            Diagram::Line => t!("Mocap.Diagram.Line").to_string(),
            Diagram::Body => t!("Mocap.Diagram.Body").to_string(),
            Diagram::Space => t!("Mocap.Diagram.Space").to_string(),
            Diagram::Wand => t!("Mocap.Diagram.Wand").to_string(),
        }
    }

    fn index(self) -> usize {
        Self::ALL.iter().position(|d| *d == self).unwrap_or(0)
    }

    /// The picture, once [`Self::decode_all`] has run (`None` before, or if
    /// it could not be decoded). Never decodes: it is called from `render`.
    pub fn image(self) -> Option<Arc<RenderImage>> {
        CACHE.get().and_then(|cache| cache[self.index()].clone())
    }

    /// Decode every picture, once per process. Six large PNGs: call it from a
    /// task.
    pub fn decode_all() {
        CACHE.get_or_init(|| Self::ALL.iter().map(|d| decode(d.png())).collect());
    }
}

static CACHE: OnceLock<Vec<Option<Arc<RenderImage>>>> = OnceLock::new();

/// The PNG as an image the UI can draw: its own loader (`img` on bytes) hands the decoded RGBA
/// frame to `RenderImage` as is, and so does this.
fn decode(bytes: &[u8]) -> Option<Arc<RenderImage>> {
    let rgba = image::load_from_memory(bytes).ok()?.into_rgba8();
    Some(Arc::new(RenderImage::new(smallvec::smallvec![
        image::Frame::new(rgba)
    ])))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_embedded_illustration_decodes() {
        for diagram in Diagram::ALL {
            let decoded = image::load_from_memory(diagram.png()).expect("a PNG");
            assert_eq!(
                (decoded.width(), decoded.height()),
                (1280, 800),
                "{diagram:?}"
            );
            assert!(decode(diagram.png()).is_some(), "{diagram:?}");
        }
    }
}
