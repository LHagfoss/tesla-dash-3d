//! Front camera intrinsics and mounting, shared by the viewer's road
//! projection and the perception stages. Tuned by eye on the public drives;
//! a per-drive calibration replaces these once there is one.

/// Front camera model, in the car frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FrontCalib {
    /// Focal length as a share of the image width.
    pub f_over_w: f32,
    /// Equidistant fisheye (r = f θ) rather than pinhole.
    pub fisheye: bool,
    /// Height above the road, metres.
    pub height: f32,
    /// Distance ahead of the car's middle, metres.
    pub ahead: f32,
    /// Downward tilt, radians.
    pub pitch: f32,
    /// Image rows below this share of the height show the bonnet.
    pub hood_v: f32,
}

impl FrontCalib {
    /// Defaults by image shape: HW4's front is 2896x1876, HW3's 1280x960.
    pub fn for_aspect(aspect: f32) -> FrontCalib {
        if aspect > 1.45 {
            // ISPRS 2026: f = 3638.7 px at 2896 px, equidistant fits best.
            FrontCalib {
                f_over_w: 3638.7 / 2896.0,
                fisheye: true,
                height: 1.42,
                ahead: 0.35,
                // The road's vanishing point sits just below the image
                // centre on the public HW4 drive: tilted slightly up.
                pitch: -0.3f32.to_radians(),
                hood_v: 0.93,
            }
        } else {
            // HW3 "main" camera, about 50 degrees across (assumed).
            FrontCalib {
                f_over_w: 0.5 / 25f32.to_radians().tan(),
                fisheye: false,
                height: 1.38,
                ahead: 0.35,
                pitch: 1.0f32.to_radians(),
                hood_v: 0.9,
            }
        }
    }
}
