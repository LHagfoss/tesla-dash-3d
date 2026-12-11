// What lies far off all round: two pictures of it, one fading into the
// other as the car moves on. See horizon.rs.

import bevy_pbr::render::{
    forward_io::VertexOutput,
    mesh_view_bindings::view,
};

// Elevation of the pictures' top and bottom rows (radians), how far the
// second has come in.
@group(constants::MATERIAL_BIND_GROUP) @binding(0) var<uniform> span: vec4<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(1) var here: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(2) var here_sampler: sampler;
@group(constants::MATERIAL_BIND_GROUP) @binding(3) var ahead: texture_2d<f32>;
@group(constants::MATERIAL_BIND_GROUP) @binding(4) var ahead_sampler: sampler;

@fragment
fn fragment(in: VertexOutput) -> @location(0) vec4<f32> {
    let d = in.world_position.xyz - view.world_position;
    // World x is east and z is south; the pictures go round from north.
    let u = atan2(d.x, -d.z) / 6.283185307;
    let v = (span.x - atan2(d.y, length(d.xz))) / (span.x - span.y);
    let uv = vec2<f32>(u, v);
    let a = textureSampleLevel(here, here_sampler, uv, 0.0);
    let b = textureSampleLevel(ahead, ahead_sampler, uv, 0.0);
    return vec4<f32>(mix(a.rgb, b.rgb, span.z), 1.0);
}
