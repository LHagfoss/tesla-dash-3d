// What lies far off all round: two pictures of it, one fading into the
// other as the car moves on. See horizon.rs.

import bevy_pbr::render::{
    forward_io::VertexOutput,
    mesh_view_bindings::view,
};

// Elevation of the pictures' top and bottom rows (radians), how far the
// second has come in, whether this is the ground.
@group(constants::MATERIAL_BIND_GROUP) @binding(0) var<uniform> span: vec4<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(1) var here: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(2) var here_sampler: sampler;
@group(constants::MATERIAL_BIND_GROUP) @binding(3) var ahead: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(4) var ahead_sampler: sampler;

// Where the two were taken (x, z, x, z), and the ground's colour close by.
@group(constants::MATERIAL_BIND_GROUP) @binding(5) var<uniform> origins: vec4<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(6) var<uniform> land: vec4<f32>;

// How high the cameras are; from how far off the ground takes the colour
// they saw that way, and from how far the picture itself, metres.
const EYE: f32 = 1.5;
const SOFT: vec2<f32> = vec2<f32>(15.0, 60.0);
const SHARP: vec2<f32> = vec2<f32>(150.0, 500.0);

// Land nobody saw up close is patchy, not one flat colour: the patches'
// sizes (metres) and how much lighter or darker and yellower or greener they
// make it.
const PATCHES: vec4<f32> = vec4<f32>(37.0, 11.0, 3.1, 0.9);
const SHARE: vec4<f32> = vec4<f32>(0.12, 0.12, 0.11, 0.09);
const YELLOWER: f32 = 0.5;

fn hash(i: vec2<i32>) -> f32 {
    var h = bitcast<u32>(i.x) * 374761393u + bitcast<u32>(i.y) * 668265263u;
    h = (h ^ (h >> 13u)) * 1274126177u;
    return f32((h ^ (h >> 16u)) & 0xffffu) / 65535.0 * 2.0 - 1.0;
}

// Smooth noise from -1 to 1, a patch a unit.
fn noise(p: vec2<f32>) -> f32 {
    let i = vec2<i32>(floor(p));
    let f = fract(p);
    let u = f * f * (3.0 - 2.0 * f);
    let north = mix(hash(i), hash(i + vec2<i32>(1, 0)), u.x);
    let south = mix(hash(i + vec2<i32>(0, 1)), hash(i + vec2<i32>(1, 1)), u.x);
    return mix(north, south, u.y);
}

// How patchy land is at a place; patches too small to see there go.
fn patchy(c: vec3<f32>, at: vec2<f32>, pixel_m: f32) -> vec3<f32> {
    var light = 0.0;
    for (var k = 0; k < 4; k++) {
        let seen = 1.0 - smoothstep(0.2, 0.6, pixel_m / PATCHES[k]);
        // Turned, each its own way, so that no grid shows.
        let a = 0.6 + 1.1 * f32(k);
        let turned = mat2x2<f32>(cos(a), sin(a), -sin(a), cos(a)) * at;
        light += SHARE[k] * seen * noise(turned / PATCHES[k]);
    }
    let hue = YELLOWER * SHARE.x * noise(at / 23.0 + 91.0);
    return c * (1.0 + 1.6 * light) * vec3<f32>(1.0 + hue, 1.0, 1.0 - hue);
}

// World x is east and z is south; the pictures go round from north.
fn place(d: vec3<f32>) -> vec2<f32> {
    let u = atan2(d.x, -d.z) / 6.283185307;
    let v = (span.x - atan2(d.y, length(d.xz))) / (span.x - span.y);
    return vec2<f32>(u, v);
}

// The ground as one picture shows it, `d` from where that was taken.
fn ground(picture: texture_2d<f32>, how: sampler, d: vec3<f32>) -> vec3<f32> {
    let at = place(d);
    let last = 1.0 - 0.5 / f32(textureDimensions(picture).y);
    let soft = textureSampleLevel(picture, how, vec2<f32>(at.x, last), 0.0).rgb;
    let sharp = textureSampleLevel(picture, how, vec2<f32>(at.x, min(at.y, last)), 0.0).rgb;
    let far = length(d.xz);
    let c = mix(land.rgb, soft, smoothstep(SOFT.x, SOFT.y, far));
    return mix(c, sharp, smoothstep(SHARP.x, SHARP.y, far));
}

@fragment
fn fragment(in: VertexOutput) -> @location(0) vec4<f32> {
    let p = in.world_position.xyz;
    // Taken here: derivatives are not allowed in a branch.
    let across = fwidth(p.xz);
    if span.w > 0.5 {
        let a = ground(here, here_sampler, vec3<f32>(p.x - origins.x, -EYE, p.z - origins.y));
        let b = ground(ahead, ahead_sampler, vec3<f32>(p.x - origins.z, -EYE, p.z - origins.w));
        let c = patchy(mix(a, b, span.z), p.xz, max(across.x, across.y));
        return vec4<f32>(c, 1.0);
    }
    let uv = place(p - view.world_position);
    let a = textureSampleLevel(here, here_sampler, uv, 0.0);
    let b = textureSampleLevel(ahead, ahead_sampler, uv, 0.0);
    return vec4<f32>(mix(a.rgb, b.rgb, span.z), 1.0);
}
