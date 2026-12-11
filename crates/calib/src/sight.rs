//! Where the cameras look, for placing cars: from the solved motion, onto
//! the road as it climbs and leans.

use crate::road::Road;
use crate::{Calibrated, Poses, ba, see};
use std::path::Path;
use tdash_core::Camera;
use tdash_core::track::{Pose, Track};
use tdash_perceive::objects::{Look, Sight};

/// No road is looked for further away, metres over the ground.
const FAR_M: f64 = 120.0;
/// Steps along a line of sight, metres.
const STEP_M: f64 = 0.5;

pub struct Measured<'a> {
    cams: Vec<Calibrated>,
    poses: Poses,
    roads: Vec<Road>,
    track: &'a Track,
}

impl<'a> Measured<'a> {
    /// What `tdash calibrate` found for a drive, if it has been run.
    pub fn load(drive_dir: &Path, track: &'a Track) -> Option<Measured<'a>> {
        let (cams, poses) = crate::load(drive_dir)?;
        let roads = poses.windows.iter().map(|w| Road::new(track, w)).collect();
        Some(Measured {
            cams,
            poses,
            roads,
            track,
        })
    }

    fn cam(&self, camera: Camera) -> Option<&Calibrated> {
        self.cams.iter().find(|c| c.camera == camera)
    }
}

impl Sight for Measured<'_> {
    fn pose(&self, camera: Camera, t: f64) -> Option<Pose> {
        let w = self.poses.window(t)?;
        let cam = self.cam(camera)?;
        let clock = w.clocks.get(&camera).copied().unwrap_or(cam.clock);
        let (pos, ax) = ba::ego(&see::base_at(self.track, t), clock, &w.at(t));
        Some(Pose {
            t_s: t + clock,
            east: pos[0],
            north: pos[1],
            heading: ax[0][0].atan2(ax[1][0]),
        })
    }

    fn look(&self, camera: Camera, t: f64, at: [f64; 2]) -> Option<Look> {
        let i = self.poses.index(t)?;
        let cam = self.cam(camera)?;
        let (from, axes) = cam.at(self.track, Some(&self.poses.windows[i]), t, at[1]);
        let uv = [at[0] * see::W as f64, at[1] * see::H as f64];
        let d = ba::apply(&axes, see::unlens(&cam.cam().p, uv));
        let flat = d[0].hypot(d[1]).max(1e-6);
        let (ue, un, rise) = (d[0] / flat, d[1] / flat, d[2] / flat);
        let h = self.pose(camera, t)?.heading;
        let (s, c) = h.sin_cos();
        // How far a spot along the line lies over the road.
        let over = |x: f64| {
            let (e, n) = (from[0] + ue * x, from[1] + un * x);
            from[2] + rise * x - self.roads[i].height(e, n)
        };
        let mut x = STEP_M;
        while x < FAR_M && over(x) > 0.0 {
            x += STEP_M;
        }
        let ground = (x < FAR_M).then(|| {
            let (a, b) = (over(x - STEP_M), over(x));
            (x - STEP_M + STEP_M * a / (a - b).max(1e-6)) as f32
        });
        let aside = ground.map_or(0.0, |x| {
            let x = f64::from(x);
            self.roads[i]
                .beside(from[0] + ue * x, from[1] + un * x)
                .1
                .abs() as f32
        });
        Some(Look {
            aside,
            dir: ((ue * s + un * c) as f32, (un * s - ue * c) as f32),
            rise: rise as f32,
            ground,
        })
    }
}
