// Clear-scene shader for the wgpu rendering core.
// Depth-tested, MSAA-resolved, camera-uniform driven. No textures or lighting.

struct Uniforms {
    view_proj: mat4x4<f32>,
    camera_pos: vec4<f32>,
    scene_origin: vec4<f32>,
    params: vec4<f32>,
};

@group(0) @binding(0) var<uniform> u: Uniforms;

struct VertexOut {
    @builtin(position) clip: vec4<f32>,
    @location(0) color: vec3<f32>,
};

@vertex
fn vs_main(
    @location(0) pos: vec3<f32>,
    @location(1) color: vec3<f32>,
    @location(2) kind: f32,
) -> VertexOut {
    var world = pos;
    if (kind > 1.5) {
        world = pos + u.scene_origin.xyz;
    } else if (kind > 0.5) {
        world = pos + vec3<f32>(u.scene_origin.x, 0.0, u.scene_origin.z);
    }

    var out: VertexOut;
    out.clip = u.view_proj * vec4<f32>(world, 1.0);
    out.color = color;
    return out;
}

@fragment
fn fs_main(in: VertexOut) -> @location(0) vec4<f32> {
    return vec4<f32>(in.color, 1.0);
}
