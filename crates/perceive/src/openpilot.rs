//! openpilot's driving model (`driving_supercombo.onnx`, MIT) on a front
//! camera that is not comma's.
//!
//! The model sees two 512x256 YUV views of the road, warped to its own
//! virtual cameras (focal 910 px and 455 px), at 20 Hz, and keeps a
//! recurrent state between steps. Layout and constants follow
//! `openpilot/selfdrive/modeld` and tinygrad's `examples/openpilot/compile_warp.py`.

use anyhow::{Context, Result, ensure};
use ort::session::Session;
use ort::value::TensorRef;
use std::path::Path;
use tdash_core::lanes::{LaneFrame, Lead, POINTS};

/// Model steps per second.
pub const RATE_HZ: f32 = 20.0;

const MW: usize = 512;
const MH: usize = 256;
/// One view packed as six 128x256 planes: four Y phases, U, V.
const VIEW: usize = 6 * (MH / 2) * (MW / 2);

/// A virtual model camera: focal length and principal point, model pixels.
struct ModelCam {
    f: f32,
    cx: f32,
    cy: f32,
}

/// The narrow view ("img").
const MED: ModelCam = ModelCam {
    f: 910.0,
    cx: 256.0,
    cy: 47.6,
};
/// The wide view ("big_img"); comma feeds it from a wide camera, we feed the
/// same front camera, so its edges repeat the border pixels.
const SBIG: ModelCam = ModelCam {
    f: 455.0,
    cx: 256.0,
    cy: 0.5 * (256.0 + 47.6),
};

/// The real front camera, in pixels of the decoded frame.
#[derive(Debug, Clone, Copy)]
pub struct FrontCam {
    pub width: usize,
    pub height: usize,
    pub f: f32,
    /// Equidistant fisheye (r = f θ) rather than pinhole.
    pub fisheye: bool,
    /// Downward tilt, radians.
    pub pitch: f32,
}

impl FrontCam {
    /// Pixel hit by a ray in the road-level frame (fwd, right, down).
    fn project(&self, fwd: f32, right: f32, down: f32) -> (f32, f32) {
        let (s, c) = self.pitch.sin_cos();
        let zc = fwd * c + down * s;
        let yc = -fwd * s + down * c;
        let (cx, cy) = (self.width as f32 / 2.0, self.height as f32 / 2.0);
        if self.fisheye {
            let rho = right.hypot(yc);
            let theta = rho.atan2(zc);
            let r = self.f * theta / rho.max(1e-6);
            (cx + right * r, cy + yc * r)
        } else {
            let zc = zc.max(1e-3);
            (cx + self.f * right / zc, cy + self.f * yc / zc)
        }
    }
}

/// Lookup tables from model pixels to source pixels, nearest neighbour and
/// clamped at the border, as openpilot's warp does.
pub struct Warp {
    cam: (usize, usize),
    /// Per view: Y index for each of 512x256 model pixels, then U/V index for
    /// each of 256x128.
    y: [Vec<u32>; 2],
    uv: [Vec<u32>; 2],
}

impl Warp {
    pub fn new(cam: &FrontCam) -> Warp {
        let lut = |m: &ModelCam, w: usize, h: usize, scale: f32| -> Vec<u32> {
            let (sw, sh) = (cam.width / scale as usize, cam.height / scale as usize);
            let mut out = Vec::with_capacity(w * h);
            for v in 0..h {
                for u in 0..w {
                    // Model pixel in full-resolution model coordinates.
                    let (mu, mv) = (u as f32 * scale, v as f32 * scale);
                    let (px, py) = cam.project(1.0, (mu - m.cx) / m.f, (mv - m.cy) / m.f);
                    let x = ((px / scale).floor() as i64).clamp(0, sw as i64 - 1) as usize;
                    let y = ((py / scale).floor() as i64).clamp(0, sh as i64 - 1) as usize;
                    out.push((y * sw + x) as u32);
                }
            }
            out
        };
        Warp {
            cam: (cam.width, cam.height),
            y: [lut(&MED, MW, MH, 1.0), lut(&SBIG, MW, MH, 1.0)],
            uv: [
                lut(&MED, MW / 2, MH / 2, 2.0),
                lut(&SBIG, MW / 2, MH / 2, 2.0),
            ],
        }
    }

    /// Fills one packed view from a planar YUV 4:2:0 frame.
    fn fill(&self, view: usize, yuv: &[u8], out: &mut [u8]) {
        let (w, h) = self.cam;
        let (y_plane, rest) = yuv.split_at(w * h);
        let (u_plane, v_plane) = rest.split_at((w / 2) * (h / 2));
        let plane = (MH / 2) * (MW / 2);
        let ylut = &self.y[view];
        for r in 0..MH / 2 {
            for c in 0..MW / 2 {
                let o = r * (MW / 2) + c;
                let at = |rr: usize, cc: usize| y_plane[ylut[rr * MW + cc] as usize];
                // Phases as in frames_to_tensor: (even row, even col),
                // (odd, even), (even, odd), (odd, odd).
                out[o] = at(2 * r, 2 * c);
                out[plane + o] = at(2 * r + 1, 2 * c);
                out[2 * plane + o] = at(2 * r, 2 * c + 1);
                out[3 * plane + o] = at(2 * r + 1, 2 * c + 1);
                let i = self.uv[view][o] as usize;
                out[4 * plane + o] = u_plane[i];
                out[5 * plane + o] = v_plane[i];
            }
        }
    }
}

pub struct Driving {
    session: Session,
    new_img: Vec<u8>,
    img_q: Vec<u8>,
    desire_q: Vec<f32>,
    feat_q: Vec<f32>,
    steps: usize,
}

const IMG_Q: [usize; 5] = [2, 5, 6, 128, 256];
const DESIRE_Q: [usize; 3] = [132, 1, 8];
const FEAT_Q: [usize; 3] = [128, 1, 512];

impl Driving {
    pub fn load(path: &Path) -> Result<Driving> {
        let env = ort::init()
            .with_name("tdash")
            .build()
            .context("starting ONNX Runtime")?;
        let session = Session::builder(&env)?
            .with_intra_threads(4)
            .map_err(|e| anyhow::anyhow!("{e}"))?
            .commit_from_file(path)
            .with_context(|| format!("loading {}", path.display()))?;
        Ok(Driving {
            session,
            new_img: vec![0; 2 * VIEW],
            img_q: vec![0; IMG_Q.iter().product()],
            desire_q: vec![0.0; DESIRE_Q.iter().product()],
            feat_q: vec![0.0; FEAT_Q.iter().product()],
            steps: 0,
        })
    }

    /// Steps run since loading; the first second or so is warm-up.
    pub fn steps(&self) -> usize {
        self.steps
    }

    /// Runs one step on a planar YUV 4:2:0 frame and returns the raw output
    /// vector (2580 floats).
    pub fn step(&mut self, warp: &Warp, yuv: &[u8]) -> Result<Vec<f32>> {
        let (w, h) = warp.cam;
        ensure!(yuv.len() >= w * h * 3 / 2, "short frame");
        let (a, b) = self.new_img.split_at_mut(VIEW);
        warp.fill(0, yuv, a);
        warp.fill(1, yuv, b);
        let desire = [0f32; 8];
        // Left-hand drive, traffic on the right.
        let traffic = [1f32, 0.0];
        // Seconds ahead the steering and speed actions aim at; they do not
        // affect the vision outputs we use.
        let action_t = [0.3f32, 0.3];
        let outputs = self.session.run(ort::inputs![
            "new_img" => TensorRef::from_array_view(([2usize, 6, 128, 256], &self.new_img[..]))?,
            "desire" => TensorRef::from_array_view(([8usize], &desire[..]))?,
            "traffic_convention" => TensorRef::from_array_view(([1usize, 2], &traffic[..]))?,
            "action_t" => TensorRef::from_array_view(([1usize, 2], &action_t[..]))?,
            "state_img_q" => TensorRef::from_array_view((IMG_Q, &self.img_q[..]))?,
            "state_desire_q" => TensorRef::from_array_view((DESIRE_Q, &self.desire_q[..]))?,
            "state_feat_q" => TensorRef::from_array_view((FEAT_Q, &self.feat_q[..]))?,
        ])?;
        let out = outputs["outputs"].try_extract_tensor::<f32>()?.1.to_vec();
        let img = outputs["next_state_img_q"].try_extract_tensor::<u8>()?.1;
        let desire = outputs["next_state_desire_q"]
            .try_extract_tensor::<f32>()?
            .1;
        let feat = outputs["next_state_feat_q"].try_extract_tensor::<f32>()?.1;
        self.img_q.copy_from_slice(img);
        self.desire_q.copy_from_slice(desire);
        self.feat_q.copy_from_slice(feat);
        self.steps += 1;
        Ok(out)
    }
}

// Output slices, from the model's `output_slices` metadata.
const LANE_LINES: usize = 0;
const LANE_LINES_PROB: usize = 528;
const ROAD_EDGES: usize = 536;
const PLAN: usize = 917;
const LEAD: usize = 1907;
const LEAD_PROB: usize = 2051;
const PLAN_WIDTH: usize = 15;

fn sigmoid(x: f32) -> f32 {
    1.0 / (1.0 + (-x.min(80.0)).exp().min(f32::MAX))
}

/// Reads lane lines, road edges, the lead car and the path from a raw
/// output vector. Means come first in each block, then log standard
/// deviations.
pub fn parse(out: &[f32], t_s: f64) -> LaneFrame {
    let lines_block = |base: usize, n: usize| -> (Vec<Vec<f32>>, Vec<f32>) {
        let half = n * POINTS * 2;
        let ys = (0..n)
            .map(|l| {
                (0..POINTS)
                    .map(|i| out[base + (l * POINTS + i) * 2])
                    .collect()
            })
            .collect();
        // Std of y over the first 10 m or so (points 0..8).
        let stds = (0..n)
            .map(|l| {
                (0..8)
                    .map(|i| out[base + half + (l * POINTS + i) * 2].exp())
                    .sum::<f32>()
                    / 8.0
            })
            .collect();
        (ys, stds)
    };
    let (lines, line_stds) = lines_block(LANE_LINES, 4);
    let (edges, edge_stds) = lines_block(ROAD_EDGES, 2);
    let line_probs = (0..4)
        .map(|i| sigmoid(out[LANE_LINES_PROB + 2 * i + 1]))
        .collect();
    // Lead block: means [3 offsets][6 times][x, y, v, a]; take the lead now.
    let prob = sigmoid(out[LEAD_PROB]);
    let lead = (prob > 0.0).then(|| Lead {
        x: out[LEAD],
        y: out[LEAD + 1],
        v: out[LEAD + 2],
        prob,
    });
    let path = (0..POINTS)
        .map(|i| [out[PLAN + i * PLAN_WIDTH], out[PLAN + i * PLAN_WIDTH + 1]])
        .collect();
    LaneFrame {
        t_s,
        lines,
        line_probs,
        line_stds,
        edges,
        edge_stds,
        lead,
        path,
    }
}
