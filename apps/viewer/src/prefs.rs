//! Viewer preferences kept between runs: video panel width and whether the
//! key help is shown. Stored as `key=value` lines in
//! `~/.config/tdash/viewer.conf`; a missing or unreadable file gives the
//! defaults.

use bevy::prelude::*;
use std::path::PathBuf;

/// Default width of the video panel, logical pixels.
pub const PANEL_W: f32 = 520.0;
pub const PANEL_MIN_W: f32 = 240.0;

#[derive(Resource, Clone, PartialEq)]
pub struct Prefs {
    pub panel_w: f32,
    pub help: bool,
}

impl Default for Prefs {
    fn default() -> Self {
        Prefs {
            panel_w: PANEL_W,
            help: true,
        }
    }
}

pub struct PrefsPlugin;

impl Plugin for PrefsPlugin {
    fn build(&self, app: &mut App) {
        app.insert_resource(load())
            .add_systems(Last, save.run_if(resource_changed::<Prefs>));
    }
}

fn path() -> Option<PathBuf> {
    let home = std::env::var_os("HOME")?;
    Some(PathBuf::from(home).join(".config/tdash/viewer.conf"))
}

fn load() -> Prefs {
    let mut p = Prefs::default();
    let Some(text) = path().and_then(|f| std::fs::read_to_string(f).ok()) else {
        return p;
    };
    for line in text.lines() {
        match line.split_once('=') {
            Some(("panel_w", v)) => {
                if let Ok(w) = v.trim().parse::<f32>() {
                    p.panel_w = w.max(PANEL_MIN_W);
                }
            }
            Some(("help", v)) => p.help = v.trim() != "0",
            _ => {}
        }
    }
    p
}

/// Writes the file when a preference changes. The panel width is only
/// committed when a resize drag ends, so this runs rarely.
fn save(prefs: Res<Prefs>) {
    let Some(f) = path() else {
        return;
    };
    let text = format!(
        "panel_w={:.0}\nhelp={}\n",
        prefs.panel_w,
        u8::from(prefs.help)
    );
    let r = f
        .parent()
        .map_or(Ok(()), std::fs::create_dir_all)
        .and_then(|()| std::fs::write(&f, text));
    if let Err(e) = r {
        warn!("could not save {}: {e}", f.display());
    }
}
