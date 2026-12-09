//! The viewing camera: follows the car, with smooth orbit, pan and zoom.
//!
//! - Chase and Top follow the car's heading. Dragging looks around; after a
//!   moment without input the view eases back behind the car.
//! - Orbit stays fixed to the world, so the car turns under it.
//!
//! Input: left drag turns, right or middle drag (or Shift + left) pans,
//! scroll or pinch zooms, V cycles the view, R resets it. Drags that start on
//! the overlay are left to the overlay.

use crate::Replay;
use crate::scene::world;
use bevy::input::gestures::PinchGesture;
use bevy::input::mouse::{AccumulatedMouseMotion, AccumulatedMouseScroll, MouseScrollUnit};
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
const RECENTRE_AFTER: f32 = 2.5;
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
    /// Focus offset in the view's ground frame: x right, y forward, metres.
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
    motion: Res<AccumulatedMouseMotion>,
    scroll: Res<AccumulatedMouseScroll>,
    mut pinch: MessageReader<PinchGesture>,
    ui: Query<&RelativeCursorPosition>,
    window: Single<&Window, With<PrimaryWindow>>,
    mut rig: ResMut<Rig>,
    mut cam: Single<&mut Transform, With<Camera3d>>,
) {
    let dt = time.delta_secs().min(0.1);
    let pose = replay.track.at(replay.t);
    let car = world(&pose);
    let heading = pose.heading as f32;
    let on_ui = ui.iter().any(|r| r.cursor_over());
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
    for b in [MouseButton::Left, MouseButton::Right, MouseButton::Middle] {
        if buttons.just_pressed(b) && !on_ui && rig.press.is_none() {
            rig.press = Some(Press {
                pan: b != MouseButton::Left || shift,
                moved: 0.0,
            });
            rig.spin = 0.0;
            debug!("drag started with {b:?}");
        }
    }
    // A release can be missed when the window loses focus or the cursor
    // leaves it mid-drag; end the drag then rather than turn on every move.
    let held = buttons.any_pressed([MouseButton::Left, MouseButton::Right, MouseButton::Middle]);
    if rig.press.is_some() && (!held || !window.focused || window.cursor_position().is_none()) {
        debug!("drag ended (held {held}, focused {})", window.focused);
        rig.press = None;
    }
    let d = motion.delta;
    if let Some(mut p) = rig.press {
        p.moved += d.length();
        rig.press = Some(p);
        if p.moved > DRAG_SLOP && d != Vec2::ZERO {
            input = true;
            if p.pan {
                // Move the focus with the cursor; faster when further out.
                let k = rig.log_dist.now.exp() * 0.0016;
                rig.pan.to += Vec2::new(-d.x, d.y) * k;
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

    // Zoom: wheel lines, trackpad pixels or pinch, all in log distance.
    let wheel = match scroll.unit {
        MouseScrollUnit::Line => scroll.delta.y * 0.12,
        MouseScrollUnit::Pixel => scroll.delta.y * 0.004,
    };
    let pinched: f32 = pinch.read().map(|p| p.0).sum();
    let zoom = if on_ui { 0.0 } else { wheel + pinched * 1.5 };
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
        rig.heading += wrap(heading - rig.heading) * ease(4.0, dt);
    }
    let k = if snap { 1.0 } else { ease(12.0, dt) };
    rig.yaw.step(k);
    rig.pitch.step(k);
    rig.log_dist.step(if snap { 1.0 } else { ease(9.0, dt) });
    let pan = rig.pan;
    rig.pan.now = pan.now + (pan.to - pan.now) * k;

    // Place the camera around the focus.
    let az = match rig.view {
        View::Orbit => rig.yaw.now,
        _ => -rig.heading + rig.yaw.now,
    };
    let dist = rig.log_dist.now.exp();
    let back = Vec3::new(az.sin(), 0.0, az.cos());
    let right = Vec3::new(back.z, 0.0, -back.x);
    let ahead = -back;
    // Chase looks a little ahead of the car, less when zoomed in or looking down.
    let lead = if rig.view == View::Chase {
        (dist * 0.33).min(10.0) * rig.pitch.now.cos()
    } else {
        0.0
    };
    let focus = car + Vec3::Y * 0.8 + ahead * (lead + rig.pan.now.y) + right * rig.pan.now.x;
    let p = rig.pitch.now;
    let mut eye = focus + (back * p.cos() + Vec3::Y * p.sin()) * dist;
    eye.y = eye.y.max(0.4);
    cam.translation = eye;
    // Top looks straight down; keep "up" on screen pointing ahead.
    let up = if p > 1.4 { ahead } else { Vec3::Y };
    cam.look_at(focus, up);
}
