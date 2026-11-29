// Cockpit screen quad shader for the wgpu backend.
//
// Group 0 is the backend's camera uniform (the same block as shader.wgsl);
// group 1 is one B1 Rgba8UnormSrgb screen texture plus a filtering sampler.
// The only per-vertex payload is the already-transformed scene position and
// the A2 quad UV rectangle. No lighting, blending or extra uniforms.

struct Uniforms {
    view_proj: mat4x4<f32>,
    camera_pos: vec4<f32>,
    scene_origin: vec4<f32>,
    params: vec4<f32>,
};
@group(0) @binding(0) var<uniform> u: Uniforms;
@group(1) @binding(0) var screen_tex: texture_2d<f32>;
@group(1) @binding(1) var screen_sampler: sampler;

struct Out {
    @builtin(position) clip: vec4<f32>,
    @location(0) uv: vec2<f32>,
};

@vertex
fn vs(@location(0) pos: vec3<f32>, @location(1) uv: vec2<f32>) -> Out {
    var out: Out;
    out.clip = u.view_proj * vec4<f32>(pos, 1.0);
    out.uv = uv;
    return out;
}

@fragment
fn fs(in: Out) -> @location(0) vec4<f32> {
    // A2 quad UVs grow upward (v=1 at the top of the panel), while WebGPU
    // texture v=0 is the first row of B1's top-to-bottom RGBA buffer. Flip v
    // so the image is upright on the screen quad.
    let image_uv = vec2<f32>(in.uv.x, 1.0 - in.uv.y);
    return textureSample(screen_tex, screen_sampler, image_uv);
}
