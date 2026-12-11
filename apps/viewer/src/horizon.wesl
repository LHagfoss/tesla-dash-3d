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
    if span.w > 0.5 {
        let a = ground(here, here_sampler, vec3<f32>(p.x - origins.x, -EYE, p.z - origins.y));
        let b = ground(ahead, ahead_sampler, vec3<f32>(p.x - origins.z, -EYE, p.z - origins.w));
        return vec4<f32>(mix(a, b, span.z), 1.0);
    }
    let uv = place(p - view.world_position);
    let a = textureSampleLevel(here, here_sampler, uv, 0.0);
    let b = textureSampleLevel(ahead, ahead_sampler, uv, 0.0);
    return vec4<f32>(mix(a.rgb, b.rgb, span.z), 1.0);
}
