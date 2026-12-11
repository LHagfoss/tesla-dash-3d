//! The viewing camera: follows the car, with smooth orbit, pan and zoom.
//!
//! - Chase and Top follow the car's heading. Dragging looks around; after a
//!   moment without input the view eases back behind the car.
//! - Orbit stays fixed to the world, so the car turns under it.
//!
//! Input: left drag turns; right or middle drag (or Shift + left) pans by
//! grabbing the ground under the cursor; trackpad two-finger scroll pans
//! too. Pinch, a mouse wheel, or Cmd/Ctrl + scroll zooms. V cycles the view,
//! R resets it. Input over the overlay is left to the overlay.

use crate::Replay;
use crate::scene::world;
use bevy::input::gestures::PinchGesture;
use bevy::input::mouse::{AccumulatedMouseScroll, MouseScrollUnit};
use bevy::prelude::*;
use bevy::ui::RelativeCursorPosition;
use bevy::window::PrimaryWindow;
use std::f32::consts::{PI, TAU};

pub struct CameraPlugin;

impl Plugin for CameraPlugin {
    fn build(&self, app: &mut App) {
        app.init_resource::<Rig>()
            .add_systems(Update, rig.after(crate::advance_clock));
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum View {
    #[default]
    Chase,
    Orbit,
    Top,
}

impl View {
    pub fn name(self) -> &'static str {
        match self {
            View::Chase => "Chase",
            View::Orbit => "Orbit",
            View::Top => "Top",
        }
    }

    pub fn next(self) -> View {
        match self {
            View::Chase => View::Orbit,
            View::Orbit => View::Top,
            View::Top => View::Chase,
        }
    }
}

const CHASE_PITCH: f32 = 0.28;
const CHASE_DIST: f32 = 18.0;
const TOP_PITCH: f32 = 1.5;
const MIN_DIST: f32 = 3.0;
const MAX_DIST: f32 = 600.0;
/// Seconds without input before Chase and Top ease back behind the car.
const RECENTRE_AFTER: f32 = 4.0;
/// Pixels a press must move before it counts as a drag.
const DRAG_SLOP: f32 = 3.0;

/// Camera state. Each control has a target, set by input, and a smoothed
/// value that follows it; the camera is placed from the smoothed values.
#[derive(Resource)]
pub struct Rig {
    pub view: View,
    /// Requested view change, set by the overlay's view button.
    pub cycle: bool,
    /// Chase/Top: offset from straight behind the car. Orbit: world azimuth.
    yaw: Smooth,
    pitch: Smooth,
    /// Distance from the focus point, smoothed in log space.
    log_dist: Smooth,
    /// Focus offset from the car on the ground, world x and z, metres. Kept
    /// in the world frame so it does not swing round when the car turns.
    pan: Smooth2,
    /// Car heading as seen by the camera, eased so small wobbles don't shake it.
    heading: f32,
    /// Turn speed carried after a drag is released, rad/s.
    spin: f32,
    idle: f32,
    press: Option<Press>,
    snap: bool,
}

#[derive(Clone, Copy)]
struct Press {
    pan: bool,
    moved: f32,
    /// Cursor position last frame, logical pixels.
    last: Vec2,
}

#[derive(Clone, Copy)]
struct Smooth {
    now: f32,
    to: f32,
}

impl Smooth {
    fn new(v: f32) -> Self {
        Smooth { now: v, to: v }
    }
    fn step(&mut self, k: f32) {
        self.now += (self.to - self.now) * k;
    }
}

#[derive(Clone, Copy)]
struct Smooth2 {
    now: Vec2,
    to: Vec2,
}

impl Default for Rig {
    fn default() -> Self {
        Rig {
            view: View::Chase,
            cycle: false,
            yaw: Smooth::new(0.0),
            pitch: Smooth::new(CHASE_PITCH),
            log_dist: Smooth::new(CHASE_DIST.ln()),
            pan: Smooth2 {
                now: Vec2::ZERO,
                to: Vec2::ZERO,
            },
            heading: 0.0,
            spin: 0.0,
            idle: 0.0,
            press: None,
            snap: true,
        }
    }
}

impl Rig {
    fn set_view(&mut self, view: View) {
        // Keep the camera where it is: convert the yaw between the
        // heading-relative and world frames.
        let follows = |v: View| v != View::Orbit;
        match (follows(self.view), follows(view)) {
            (true, false) => {
                self.yaw.now += -self.heading;
                self.yaw.to += -self.heading;
            }
            (false, true) => {
                self.yaw.now = wrap(self.yaw.now + self.heading);
                self.yaw.to = 0.0;
            }
            _ => {}
        }
        self.view = view;
        match view {
            View::Chase => self.pitch.to = CHASE_PITCH,
            View::Top => {
                self.pitch.to = TOP_PITCH;
                self.yaw.to = 0.0;
            }
            View::Orbit => {}
        }
        self.pan.to = Vec2::ZERO;
        self.idle = 0.0;
    }

    /// The `k`th of an even spread of views around the car (`--shot-wander`).
    pub fn wander(&mut self, k: u32) {
        let spread = |step: f64, from: f32, to: f32| {
            from + (to - from) * (f64::from(k) * step).fract() as f32
        };
        self.yaw = Smooth::new(spread(0.7549, -1.2, 1.2));
        self.pitch = Smooth::new(spread(0.5698, 0.1, 0.8));
        self.log_dist = Smooth::new(spread(0.6180, 9f32.ln(), 40f32.ln()));
        self.idle = 0.0;
    }

    fn reset(&mut self) {
        let view = if self.view == View::Orbit {
            View::Chase
        } else {
            self.view
        };
        self.set_view(view);
        self.yaw.to = 0.0;
        self.log_dist.to = CHASE_DIST.ln();
        self.spin = 0.0;
    }
}

/// Angle wrapped to (-PI, PI].
fn wrap(a: f32) -> f32 {
    (a + PI).rem_euclid(TAU) - PI
}

/// Fraction to move towards a target this frame, for a rate in 1/s.
fn ease(rate: f32, dt: f32) -> f32 {
    1.0 - (-rate * dt).exp()
}

fn rig(
    replay: Res<Replay>,
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    buttons: Res<ButtonInput<MouseButton>>,
    scroll: Res<AccumulatedMouseScroll>,
    mut pinch: MessageReader<PinchGesture>,
    ui: Query<&RelativeCursorPosition>,
    window: Single<&Window, With<PrimaryWindow>>,
    shot: Option<Res<crate::Shot>>,
    mut rig: ResMut<Rig>,
    cam: Single<
        (&Camera, &GlobalTransform, &mut Transform),
        (With<Camera3d>, Without<crate::glass::Backdrop>),
    >,
) {
    let (camera, cam_global, mut cam) = cam.into_inner();
    let dt = time.delta_secs().min(0.1);
    let pose = replay.track.at(replay.t);
    let car = world(&pose);
    let heading = pose.heading as f32;
    // Nobody steers a saved frame: the mouse may rest on its window.
    let on_ui = shot.is_some() || ui.iter().any(|r| r.cursor_over());
    let mut input = false;

    if keys.just_pressed(KeyCode::KeyV) || std::mem::take(&mut rig.cycle) {
        let v = rig.view.next();
        rig.set_view(v);
    }
    if keys.just_pressed(KeyCode::KeyR) {
        rig.reset();
    }

    // Drag: starts only off the overlay, and only once it has moved.
    let shift = keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight);
    let cursor = window.cursor_position();
    for b in [MouseButton::Left, MouseButton::Right, MouseButton::Middle] {
        if buttons.just_pressed(b)
            && !on_ui
            && rig.press.is_none()
            && let Some(c) = cursor
        {
            rig.press = Some(Press {
                pan: b != MouseButton::Left || shift,
                moved: 0.0,
                last: c,
            });
            rig.spin = 0.0;
            debug!("drag started with {b:?}");
        }
    }
    // A release can be missed when the window loses focus or the cursor
    // leaves it mid-drag; end the drag then rather than turn on every move.
    let held = buttons.any_pressed([MouseButton::Left, MouseButton::Right, MouseButton::Middle]);
    if rig.press.is_some() && (!held || !window.focused || cursor.is_none()) {
        debug!("drag ended (held {held}, focused {})", window.focused);
        rig.press = None;
    }
    let ground_y = car.y;
    let grab =
        |from: Vec2, to: Vec2, dist: f32| pan_delta(camera, cam_global, from, to, ground_y, dist);
    if let (Some(mut p), Some(c)) = (rig.press, cursor) {
        let d = c - p.last;
        p.last = c;
        p.moved += d.length();
        rig.press = Some(p);
        if p.moved > DRAG_SLOP && d != Vec2::ZERO {
            input = true;
            if p.pan {
                let delta = grab(c - d, c, rig.log_dist.now.exp());
                rig.pan.to += delta;
            } else {
                let turn = -d.x * 0.006;
                rig.yaw.to += turn;
                rig.spin = rig.spin * 0.5 + 0.5 * turn / dt.max(1e-3);
                rig.pitch.to = (rig.pitch.to + d.y * 0.004).clamp(0.04, 1.52);
            }
        } else if !p.pan {
            rig.spin *= 1.0 - ease(20.0, dt);
        }
    } else if rig.spin.abs() > 1e-3 {
        // Glide after release.
        rig.yaw.to += rig.spin * dt;
        rig.spin *= 1.0 - ease(5.0, dt);
        input = true;
    }

    // Scroll: a trackpad (pixel deltas) pans like a map, a mouse wheel (line
    // deltas) zooms; Cmd or Ctrl makes a trackpad zoom. Pinch always zooms.
    let modifier = keys.any_pressed([
        KeyCode::SuperLeft,
        KeyCode::SuperRight,
        KeyCode::ControlLeft,
        KeyCode::ControlRight,
    ]);
    let mut zoom: f32 = pinch.read().map(|p| p.0).sum::<f32>() * 1.5;
    match scroll.unit {
        MouseScrollUnit::Line => zoom += scroll.delta.y * 0.12,
        MouseScrollUnit::Pixel if modifier => zoom += scroll.delta.y * 0.004,
        MouseScrollUnit::Pixel => {
            if scroll.delta != Vec2::ZERO
                && !on_ui
                && rig.press.is_none()
                && let Some(c) = cursor
            {
                input = true;
                let delta = grab(c, c + scroll.delta, rig.log_dist.now.exp());
                rig.pan.to += delta;
            }
        }
    }
    if on_ui {
        zoom = 0.0;
    }
    if zoom != 0.0 {
        input = true;
        rig.log_dist.to = (rig.log_dist.to - zoom).clamp(MIN_DIST.ln(), MAX_DIST.ln());
    }

    // Ease back behind the car after a pause, but keep the zoom.
    rig.idle = if input { 0.0 } else { rig.idle + dt };
    if rig.view != View::Orbit && rig.idle > RECENTRE_AFTER {
        let k = ease(1.5, dt);
        rig.yaw.to *= 1.0 - k;
        rig.pan.to *= 1.0 - k;
        let pitch = if rig.view == View::Top {
            TOP_PITCH
        } else {
            CHASE_PITCH
        };
        rig.pitch.to += (pitch - rig.pitch.to) * k;
    }

    // Smooth everything; on a jump in time, snap.
    let snap = replay.jumped || std::mem::take(&mut rig.snap);
    if snap {
        rig.heading = heading;
    } else {
        // Through a jump it keeps up with the car, however it turns.
        let rate = if replay.goal.is_some() { 14.0 } else { 4.0 };
        rig.heading += wrap(heading - rig.heading) * ease(rate, dt);
    }
    let k = if snap { 1.0 } else { ease(12.0, dt) };
    rig.yaw.step(k);
    rig.pitch.step(k);
    rig.log_dist.step(if snap { 1.0 } else { ease(9.0, dt) });
    // Panning follows the hand closely, so the grabbed ground stays put.
    let kp = if snap { 1.0 } else { ease(22.0, dt) };
    let pan = rig.pan;
    rig.pan.now = pan.now + (pan.to - pan.now) * kp;

    // Place the camera around the focus.
    let az = match rig.view {
        View::Orbit => rig.yaw.now,
        _ => -rig.heading + rig.yaw.now,
    };
    let dist = rig.log_dist.now.exp();
    let back = Vec3::new(az.sin(), 0.0, az.cos());
    let ahead = -back;
    // Chase looks a little ahead of the car, less when zoomed in or looking down.
    let lead = if rig.view == View::Chase {
        (dist * 0.33).min(10.0) * rig.pitch.now.cos()
    } else {
        0.0
    };
    let pan = Vec3::new(rig.pan.now.x, 0.0, rig.pan.now.y);
    let focus = car + Vec3::Y * 0.8 + ahead * lead + pan;
    let p = rig.pitch.now;
    let mut eye = focus + (back * p.cos() + Vec3::Y * p.sin()) * dist;
    eye.y = eye.y.max(0.4);
    cam.translation = eye;
    // Top looks straight down; keep "up" on screen pointing ahead.
    let up = if p > 1.4 { ahead } else { Vec3::Y };
    cam.look_at(focus, up);
}

/// Ground offset that keeps the ground point under `from` under `to`, as
/// world x and z. Falls back to a screen-scaled move when a ray misses the
/// ground or hits it far away (near the horizon).
fn pan_delta(
    camera: &Camera,
    global: &GlobalTransform,
    from: Vec2,
    to: Vec2,
    ground_y: f32,
    dist: f32,
) -> Vec2 {
    let hit = |p: Vec2| {
        let ray = camera.viewport_to_world(global, p).ok()?;
        let t = ray.intersect_plane(Vec3::Y * ground_y, InfinitePlane3d::new(Vec3::Y))?;
        let at = ray.get_point(t);
        (at.xz().distance(global.translation().xz()) < dist * 4.0 + 20.0).then_some(at)
    };
    if let (Some(a), Some(b)) = (hit(from), hit(to)) {
        return (a - b).xz();
    }
    // Screen-aligned: right along the camera's right, up along its forward.
    let d = (to - from) * dist * 0.0016;
    let right = global.right().xz().normalize_or_zero();
    let fwd = global.forward().xz().normalize_or_zero();
    -right * d.x + fwd * d.y
}
