// Frosted glass for overlay cards: the scene behind the card, blurred and
// tinted, with rounded corners and a faint lit edge. See glass.rs.

struct UiVertexOutput {
    @location(0) uv: vec2<f32>,
    @location(1) border_widths: vec4<f32>,
    @location(2) border_radius_x: vec4<f32>,
    @location(3) border_radius_y: vec4<f32>,
    @location(4) @interpolate(flat) size: vec2<f32>,
    @builtin(position) position: vec4<f32>,
};

@group(1) @binding(0) var<uniform> tint: vec4<f32>;
@group(1) @binding(1) var<uniform> scale: vec4<f32>;
@group(1) @binding(2) var backdrop: texture_2d<f32>;
@group(1) @binding(3) var backdrop_sampler: sampler;

// Signed distance to a rounded box centred on the origin.
fn rounded_box(p: vec2<f32>, half: vec2<f32>, r: f32) -> f32 {
    let q = abs(p) - half + vec2(r);
    return length(max(q, vec2(0.0))) + min(max(q.x, q.y), 0.0) - r;
}

@fragment
fn fragment(in: UiVertexOutput) -> @location(0) vec4<f32> {
    let uv = in.position.xy * scale.xy;

    // 32 taps on a golden-angle spiral, up to 5 backdrop texels out; with
    // linear filtering on the 1/16 size image that is a wide, soft blur.
    var sum = vec3(0.0);
    let n = 32.0;
    for (var i = 0; i < 32; i++) {
        let f = f32(i);
        let r = sqrt((f + 0.5) / n) * 5.0;
        let a = f * 2.39996;
        let o = vec2(cos(a), sin(a)) * r * scale.zw;
        sum += textureSampleLevel(backdrop, backdrop_sampler, uv + o, 0.0).rgb;
    }
    // Mostly grey: keep a little of the scene's colour, then the tint.
    let blurred = sum / n;
    let grey = dot(blurred, vec3(0.2126, 0.7152, 0.0722));
    var c = mix(mix(vec3(grey), blurred, 0.45), tint.rgb, tint.a);

    // Rounded corners: Bevy passes the radius per corner; cards use one.
    let p = (in.uv - 0.5) * in.size;
    let r = min(in.border_radius_x.x, min(in.size.x, in.size.y) * 0.5);
    let d = rounded_box(p, in.size * 0.5, r);
    let alpha = saturate(0.5 - d);

    // A faint inner edge, brighter along the top, and a slight sheen.
    let edge = saturate(1.0 - abs(d + 0.75)) * mix(0.1, 0.03, in.uv.y);
    c += vec3(edge) + vec3(0.012 * (1.0 - in.uv.y));
    return vec4(c, alpha);
}
