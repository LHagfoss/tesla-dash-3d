//! Where each camera sits on the car and how it sees, for placing
//! detections on the ground.
//!
//! HW4 mounts and fields of view come from dashsplat's footage-fitted rig
//! (`~/code/dashsplat/pipeline/calib/REPORT.md`, one Model 3 HW4): position
//! from the rear axle on the ground (x forward, y left, z up), yaw (positive
//! left) and pitch (positive up), and the sensor's horizontal field of view
//! for an equidistant fisheye. Roll differs between cars and is fitted per
//! drive (`objects::calibrate_tilt`). The front
//! camera's height and tilt follow our own `FrontCalib`, and the other
//! cameras move up or down with it, so a taller car keeps one consistent
//! rig. HW3 cameras are not covered yet.

use glam_lite::Vec3;
use serde::{Deserialize, Serialize};
use tdash_core::Camera;
use tdash_core::camera::FrontCalib;

/// Rear axle to the car's middle (half a Model 3 wheelbase), metres.
const AXLE_TO_MIDDLE: f32 = 2.875 / 2.0;
/// Front camera height in the dashsplat rig, metres.
const RIG_FRONT_Z: f32 = 1.302;

#[derive(Debug, Clone, Copy)]
pub struct Mount {
    /// Position from the car's middle on the ground: forward, left, up.
    pub pos: Vec3,
    pub yaw: f32,
    pub pitch: f32,
    /// Turn about the optical axis, radians (fitted per drive; starts at 0).
    pub roll: f32,
    /// Horizontal field of view across the full sensor width, radians.
    pub hfov: f32,
    pub lens: Lens,
}

/// How a lens strays from an ideal equidistant fisheye, as measured by
/// `tdash calibrate` (all zero without it).
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Lens {
    /// r = focal (θ + k1 θ³ + k2 θ⁵).
    pub k: [f32; 2],
    /// Where the optical axis meets the image, from its middle (right,
    /// down), as a share of the width.
    pub centre: [f32; 2],
}

impl Lens {
    /// Distance from the axis (focal lengths) at `theta`.
    pub fn radius(&self, theta: f32) -> f32 {
        let t2 = theta * theta;
        theta * (1.0 + self.k[0] * t2 + self.k[1] * t2 * t2)
    }

    /// The angle that lands at `r` focal lengths from the axis.
    fn angle(&self, r: f32) -> f32 {
        let mut th = r;
        if self.k != [0.0; 2] {
            for _ in 0..6 {
                let t2 = th * th;
                let slope = 1.0 + 3.0 * self.k[0] * t2 + 5.0 * self.k[1] * t2 * t2;
                th -= (self.radius(th) - r) / slope.max(0.2);
            }
        }
        th
    }
}

/// The HW4 mount of `camera`, adjusted to the front calibration in use.
pub fn hw4(camera: Camera, front: &FrontCalib) -> Mount {
    let (x, y, z, yaw, pitch, hfov) = match camera {
        Camera::Front => (1.721, 0.038, 1.302, -0.38, 0.01, 46.2),
        Camera::Back => (-0.977, 0.052, 0.836, 179.24, -33.32, 180.3),
        Camera::LeftPillar => (0.944, 0.697, 1.260, 70.32, -4.13, 83.0),
        Camera::RightPillar => (0.948, -0.709, 1.263, -68.76, -4.40, 83.6),
        Camera::LeftRepeater => (2.389, 0.911, 0.733, 142.84, -4.81, 83.3),
        Camera::RightRepeater => (2.402, -0.898, 0.725, -141.83, -3.11, 83.2),
    };
    let lift = front.height - RIG_FRONT_Z;
    let mut m = Mount {
        pos: Vec3::new(x - AXLE_TO_MIDDLE, y, z + lift),
        yaw: f32::to_radians(yaw),
        pitch: f32::to_radians(pitch),
        roll: 0.0,
        hfov: f32::to_radians(hfov),
        lens: Lens::default(),
    };
    if camera == Camera::Front {
        // Our front model: its own focal length and tilt (down positive).
        m.pos.x = front.ahead;
        m.pitch = -front.pitch;
    }
    m
}

impl Mount {
    /// Focal length for an image `width` pixels wide (equidistant fisheye).
    pub fn focal(&self, width: f32, camera: Camera, front: &FrontCalib) -> f32 {
        if camera == Camera::Front {
            front.f_over_w * width
        } else {
            (width / 2.0) / (self.hfov / 2.0)
        }
    }

    /// Ray through pixel (u, v) of a `w`x`h` image, in the car frame
    /// (forward, left, up).
    pub fn ray(&self, u: f32, v: f32, w: f32, h: f32, f: f32) -> Vec3 {
        let [cx, cy] = self.lens.centre;
        let (dx, dy) = ((u - w / 2.0 - cx * w) / f, (v - h / 2.0 - cy * w) / f);
        let r = dx.hypot(dy);
        let (s, c) = self.lens.angle(r).sin_cos();
        let k = if r > 1e-6 { s / r } else { 1.0 };
        self.car_dir(dx * k, dy * k, c)
    }

    /// The camera's own axes (right, down, forward, as an image sees them)
    /// in the car frame (forward, left, up).
    pub fn axes(&self) -> [Vec3; 3] {
        [
            self.car_dir(1.0, 0.0, 0.0),
            self.car_dir(0.0, 1.0, 0.0),
            self.car_dir(0.0, 0.0, 1.0),
        ]
    }

    /// A direction in the camera frame (right, down, forward) in the car
    /// frame (forward, left, up).
    fn car_dir(&self, right: f32, down: f32, fwd: f32) -> Vec3 {
        // The roll turns the image about the optical axis.
        let (sr, cr) = self.roll.sin_cos();
        let (right, down) = (right * cr - down * sr, right * sr + down * cr);
        // Level camera looking along +x: forward, left = -right, up = -down.
        let level = Vec3::new(fwd, -right, -down);
        // Pitch up about the left axis, then yaw left about up.
        let (sp, cp) = self.pitch.sin_cos();
        let pitched = Vec3::new(
            level.x * cp - level.z * sp,
            level.y,
            level.x * sp + level.z * cp,
        );
        let (sy, cy) = self.yaw.sin_cos();
        Vec3::new(
            pitched.x * cy - pitched.y * sy,
            pitched.x * sy + pitched.y * cy,
            pitched.z,
        )
    }

    /// Where the ray through (u, v) meets the flat road, car frame, if it
    /// points down.
    pub fn ground(&self, u: f32, v: f32, w: f32, h: f32, f: f32) -> Option<Vec3> {
        let r = self.ray(u, v, w, h, f);
        if r.z > -1e-3 {
            return None;
        }
        let s = -self.pos.z / r.z;
        Some(self.pos + r * s)
    }
}

/// A camera as fitted to one drive (`stages/objects/rig.json`), for later
/// stages that need the cameras' poses (splats).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Fitted {
    pub camera: Camera,
    /// From the car's middle on the ground: forward, left, up, metres.
    pub pos: [f32; 3],
    pub yaw: f32,
    pub pitch: f32,
    pub roll: f32,
    pub hfov: f32,
    /// Equidistant fisheye focal length at `width`, pixels.
    pub focal: f32,
    pub width: f32,
    pub height: f32,
    #[serde(default)]
    pub lens: Lens,
}

impl Fitted {
    pub fn mount(&self) -> Mount {
        Mount {
            pos: Vec3::new(self.pos[0], self.pos[1], self.pos[2]),
            yaw: self.yaw,
            pitch: self.pitch,
            roll: self.roll,
            hfov: self.hfov,
            lens: self.lens,
        }
    }
}

/// A tiny vector type, to avoid a maths dependency for a few operations.
pub mod glam_lite {
    use std::ops::{Add, Mul};

    #[derive(Debug, Clone, Copy, PartialEq, Default)]
    pub struct Vec3 {
        pub x: f32,
        pub y: f32,
        pub z: f32,
    }

    impl Vec3 {
        pub const fn new(x: f32, y: f32, z: f32) -> Vec3 {
            Vec3 { x, y, z }
        }
    }

    impl Add for Vec3 {
        type Output = Vec3;
        fn add(self, o: Vec3) -> Vec3 {
            Vec3::new(self.x + o.x, self.y + o.y, self.z + o.z)
        }
    }

    impl Mul<f32> for Vec3 {
        type Output = Vec3;
        fn mul(self, s: f32) -> Vec3 {
            Vec3::new(self.x * s, self.y * s, self.z * s)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn front() -> FrontCalib {
        FrontCalib::for_aspect(2896.0 / 1876.0)
    }

    #[test]
    fn front_centre_row_below_horizon_hits_ahead() {
        let f = front();
        let m = hw4(Camera::Front, &f);
        let (w, h) = (2896.0, 1876.0);
        let fl = m.focal(w, Camera::Front, &f);
        // A pixel 100 px below the centre lands ahead on the road.
        let p = m.ground(w / 2.0, h / 2.0 + 100.0, w, h, fl).unwrap();
        assert!(p.x > 20.0 && p.x < 80.0, "{p:?}");
        assert!(p.y.abs() < 0.5);
    }

    #[test]
    fn left_repeater_looks_back_and_left() {
        let f = front();
        let m = hw4(Camera::LeftRepeater, &f);
        let (w, h) = (1448.0, 938.0);
        let fl = m.focal(w, Camera::LeftRepeater, &f);
        let p = m.ground(w / 2.0, h * 0.8, w, h, fl).unwrap();
        assert!(p.x < 0.0 && p.y > 0.5, "{p:?}");
    }

    #[test]
    fn back_looks_back() {
        let f = front();
        let m = hw4(Camera::Back, &f);
        let fl = m.focal(1448.0, Camera::Back, &f);
        let p = m.ground(724.0, 600.0, 1448.0, 938.0, fl).unwrap();
        assert!(p.x < -2.0 && p.y.abs() < 1.0, "{p:?}");
    }
}
