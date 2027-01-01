//! Making an animation of the take under review: its motion is written as a `.bvh` beside this editor's file, on the
//! character the scene shows, and imported, which leaves a skeleton and an `.animseq` in the project.

use super::SessionModel;
use asset_import::ImportMode;
use editor_task_queue::{TaskDescription, TaskDuration};
use engine_fs::virtual_fs;
use mocap_capture::{take_to_bvh, Character};
use parking_lot::Mutex;
use rust_i18n::t;
use std::path::{Path, PathBuf};
use std::sync::{Arc, OnceLock};

/// The character that ships with the plugin (a humanoid glTF: any other can replace it, bones are found by name).
static CHARACTER_GLB: &[u8] = include_bytes!("../../assets/character.glb");

fn bundled() -> Option<Arc<Character>> {
    static CHARACTER: OnceLock<Option<Arc<Character>>> = OnceLock::new();
    CHARACTER
        .get_or_init(|| match Character::from_glb(CHARACTER_GLB) {
            Ok(character) => Some(Arc::new(character)),
            Err(error) => {
                tracing::error!("the bundled character did not load: {error}");
                None
            }
        })
        .clone()
}

/// What the task that makes an animation ended with, for the status line.
pub(super) type AnimationSlot = Arc<Mutex<Option<String>>>;

impl SessionModel {
    /// The character that shows the motion: the one chosen, else the one that ships.
    pub fn character(&self) -> Option<Arc<Character>> {
        self.chosen_character.clone().or_else(bundled)
    }

    pub fn choose_character(&mut self, character: Arc<Character>) {
        self.chosen_character = Some(character);
    }

    /// Writes the take's motion beside this editor's file and imports it, as an editor task; the status line says how it
    /// went. Nothing in the project is overwritten.
    pub fn make_animation(&mut self) {
        let (Some(take), Some(character)) = (self.take.clone(), self.character()) else {
            return;
        };
        self.making_animation = true;
        let file = free_file(&self.path, &take.meta.name);
        let slot = Arc::clone(&self.animation_slot);
        let title = t!("Mocap.Task.MakeAnimation", name = take.meta.name).to_string();
        let unsent = super::unsent(
            &self.animation_slot,
            t!("Mocap.Status.NoAnimation", error = super::DID_NOT_FINISH).to_string(),
        );
        editor_task_queue::global().submit(
            TaskDescription::new(title, "mocap.file", TaskDuration::Short),
            move |ctx| {
                ctx.set_phase("Posing the character");
                let made = take_to_bvh(&take, &character).and_then(|text| {
                    virtual_fs::save_file(&file, text.as_bytes()).map_err(|error| error.to_string())
                });
                *slot.lock() = Some(match &made {
                    Ok(()) if import(&file) => {
                        t!("Mocap.Status.AnimationImporting", path = file.display()).to_string()
                    }
                    Ok(()) => {
                        t!("Mocap.Status.AnimationNotImported", path = file.display()).to_string()
                    }
                    Err(error) => t!("Mocap.Status.NoAnimation", error = error).to_string(),
                });
                unsent.disarm();
                made
            },
        );
    }

    /// Takes in what the task ended with.
    pub(super) fn take_animation_result(&mut self) -> bool {
        let Some(status) = self.animation_slot.lock().take() else {
            return false;
        };
        self.making_animation = false;
        self.status = status;
        true
    }
}

/// The first `.bvh` named `name` beside `beside` that does not exist yet.
fn free_file(beside: &Path, name: &str) -> PathBuf {
    // The name is the recording's; a file of one may come from anywhere.
    let name: String = name
        .chars()
        .map(|c| {
            if c.is_alphanumeric() || " -_".contains(c) {
                c
            } else {
                '_'
            }
        })
        .collect();
    let first = std::iter::once(beside.with_file_name(format!("{name}.bvh")));
    let others = (2..).map(|n| beside.with_file_name(format!("{name}_{n}.bvh")));
    first
        .chain(others)
        .find(|file| !virtual_fs::is_file(file))
        .unwrap_or_else(|| beside.with_extension("bvh"))
}

/// Starts the import of `file` as the project imports such files. False when nothing takes them (the plugin that does is
/// off) or no project is open.
fn import(file: &Path) -> bool {
    let (Some(project), Some(importer)) = (
        engine_state::get_project_path(),
        asset_import::importer_for("bvh"),
    ) else {
        return false;
    };
    let folder = file.parent().unwrap_or(Path::new(""));
    let options = importer.stored_options(&importer.asset_path(folder, file), "bvh", None);
    let options = Arc::new(Mutex::new(options));
    asset_import::submit_import(
        PathBuf::from(project),
        vec![file.to_path_buf()],
        ImportMode::Link,
        options,
    );
    true
}

#[cfg(test)]
mod tests {
    use super::free_file;

    #[test]
    fn it_never_takes_the_name_of_a_file_that_exists() {
        let folder = tempfile::tempdir().expect("a folder");
        let take = folder.path().join("session.mocap");
        assert_eq!(free_file(&take, "walk"), folder.path().join("walk.bvh"));
        engine_fs::virtual_fs::write_file(&folder.path().join("walk.bvh"), b"mine")
            .expect("written");
        assert_eq!(free_file(&take, "walk"), folder.path().join("walk_2.bvh"));
        assert_eq!(
            free_file(&take, "../walk"),
            folder.path().join("___walk.bvh")
        );
    }
}
