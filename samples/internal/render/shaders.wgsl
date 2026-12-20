struct Globals {
  view_projection: mat4x4f,
  sun_projection: mat4x4f,
  eye: vec4f,
  // To the sun, and the size of a shadow texel in meters.
  sun: vec4f,
  // The directions of the screen, from the eye.
  right: vec4f,
  up: vec4f,
  forward: vec4f,
  // The sizes of the scene and of the window, in logical pixels.
  size: vec4f,
}

@group(0) @binding(0) var<uniform> globals: Globals;
@group(0) @binding(1) var shadow_map: texture_depth_2d;
@group(0) @binding(2) var shadow_sampler: sampler_comparison;
@group(0) @binding(1) var atlas: texture_2d<f32>;
@group(0) @binding(2) var atlas_sampler: sampler;

fn to_linear(c: vec3f) -> vec3f { return pow(c, vec3f(2.2)); }
fn to_screen(c: vec3f) -> vec4f { return vec4f(pow(c, vec3f(1.0 / 2.2)), 1.0); }

fn sky_color(direction: vec3f) -> vec3f {
  let height = clamp(direction.y, -1.0, 1.0);
  let horizon = vec3f(0.36, 0.43, 0.52);
  let above = mix(horizon, vec3f(0.07, 0.14, 0.28), pow(max(height, 0.0), 0.6));
  return mix(above, vec3f(0.10, 0.11, 0.13), smoothstep(0.0, -0.25, height));
}

// Sky

struct SkyOut {
  @builtin(position) position: vec4f,
  @location(0) direction: vec3f,
}

@vertex
fn vs_sky(@builtin(vertex_index) index: u32) -> SkyOut {
  let corner = vec2f(f32((index << 1u) & 2u), f32(index & 2u)) * 2.0 - 1.0;
  let direction = globals.forward.xyz + corner.x * globals.right.xyz + corner.y * globals.up.xyz;
  return SkyOut(vec4f(corner, 0.0, 1.0), direction);
}

@fragment
fn fs_sky(in: SkyOut) -> @location(0) vec4f {
  return to_screen(sky_color(normalize(in.direction)));
}

// Solids

struct SolidIn {
  @location(0) position: vec3f,
  @location(1) normal: vec3f,
  @location(2) row0: vec4f,
  @location(3) row1: vec4f,
  @location(4) row2: vec4f,
  @location(5) color: vec4f,
}

struct SolidOut {
  @builtin(position) position: vec4f,
  @location(0) world: vec3f,
  @location(1) normal: vec3f,
  @location(2) @interpolate(flat) color: vec4f,
}

fn to_world(in: SolidIn, v: vec4f) -> vec3f {
  return vec3f(dot(in.row0, v), dot(in.row1, v), dot(in.row2, v));
}

@vertex
fn vs_solid(in: SolidIn) -> SolidOut {
  let world = to_world(in, vec4f(in.position, 1.0));
  return SolidOut(globals.view_projection * vec4f(world, 1.0), world, to_world(in, vec4f(in.normal, 0.0)), in.color);
}

@vertex
fn vs_shadow(in: SolidIn) -> @builtin(position) vec4f {
  return globals.sun_projection * vec4f(to_world(in, vec4f(in.position, 1.0)), 1.0);
}

fn sunlight(world: vec3f, normal: vec3f) -> f32 {
  // The offset moves the point out of its own shadow.
  let p = globals.sun_projection * vec4f(world + normal * globals.sun.w * 2.0, 1.0);
  let uv = vec2f(p.x, -p.y) * 0.5 + 0.5;
  let texel = 1.0 / vec2f(textureDimensions(shadow_map));
  var light = 0.0;
  for (var y = -1; y <= 1; y++) {
    for (var x = -1; x <= 1; x++) {
      light += textureSampleCompareLevel(shadow_map, shadow_sampler, uv + vec2f(f32(x), f32(y)) * texel, p.z);
    }
  }
  let is_outside = any(uv < vec2f(0.0)) || any(uv > vec2f(1.0));
  return select(light / 9.0, 1.0, is_outside);
}

// One line for each meter, and a stronger one for each ten meters.
fn grid(p: vec2f, width: vec2f, spacing: f32) -> f32 {
  let distance = abs(fract(p / spacing - 0.5) - 0.5) * spacing;
  let line = 1.0 - smoothstep(vec2f(0.0), width * 1.5, distance);
  let fade = 1.0 - smoothstep(0.1 * spacing, 0.5 * spacing, max(width.x, width.y));
  return max(line.x, line.y) * fade;
}

@fragment
fn fs_solid(in: SolidOut) -> @location(0) vec4f {
  let width = fwidth(in.world.xz);
  let normal = normalize(in.normal);
  let to_eye = globals.eye.xyz - in.world;
  let distance = length(to_eye);
  let view = to_eye / distance;

  var base = to_linear(in.color.rgb);
  if (in.color.a < 0.5) {
    base = vec3f(0.12, 0.13, 0.15);
    if (normal.y > 0.9) {
      base += vec3f(0.07) * grid(in.world.xz, width, 1.0) + vec3f(0.12) * grid(in.world.xz, width, 10.0);
    }
  }

  let sun = max(dot(normal, globals.sun.xyz), 0.0) * sunlight(in.world, normal);
  let ambient = mix(vec3f(0.20, 0.19, 0.18), vec3f(0.42, 0.50, 0.62), normal.y * 0.5 + 0.5);
  let shine = pow(max(dot(normal, normalize(view + globals.sun.xyz)), 0.0), 40.0) * 0.18 * sun;
  let rim = pow(1.0 - max(dot(normal, view), 0.0), 4.0) * 0.06;
  let lit = base * (ambient + vec3f(1.25, 1.17, 1.02) * sun) + shine + rim;
  return to_screen(mix(lit, sky_color(-view), 1.0 - exp(-distance * 0.0025)));
}

// Lines and points

struct MarkOut {
  @builtin(position) position: vec4f,
  @location(0) color: vec4f,
  @location(1) corner: vec2f,
}

@vertex
fn vs_line(@location(0) position: vec3f, @location(1) color: vec4f) -> MarkOut {
  return MarkOut(globals.view_projection * vec4f(position, 1.0), color, vec2f(0.0));
}

@vertex
fn vs_point(
  @builtin(vertex_index) index: u32,
  @location(0) center: vec3f,
  @location(1) size: f32,
  @location(2) color: vec4f,
) -> MarkOut {
  let x = select(-1.0, 1.0, index == 1u || index == 2u || index == 4u);
  let y = select(-1.0, 1.0, index == 2u || index == 4u || index == 5u);
  var position = globals.view_projection * vec4f(center, 1.0);
  position.x += x * size / globals.size.x * position.w;
  position.y += y * size / globals.size.y * position.w;
  return MarkOut(position, color, vec2f(x, y));
}

@fragment
fn fs_mark(in: MarkOut) -> @location(0) vec4f {
  if (dot(in.corner, in.corner) > 1.0) { discard; }
  return in.color;
}

// A mark inside or behind a solid is faint, so a joint in a body stays visible.
@fragment
fn fs_hidden(in: MarkOut) -> @location(0) vec4f {
  if (dot(in.corner, in.corner) > 1.0) { discard; }
  return vec4f(in.color.rgb, 0.35 * in.color.a);
}

// Overlay

struct OverlayOut {
  @builtin(position) position: vec4f,
  @location(0) uv: vec2f,
  @location(1) color: vec4f,
}

@vertex
fn vs_overlay(@location(0) pixel: vec2f, @location(1) uv: vec2f, @location(2) color: vec4f) -> OverlayOut {
  let position = vec2f(2.0, -2.0) * pixel / globals.size.zw + vec2f(-1.0, 1.0);
  return OverlayOut(vec4f(position, 0.0, 1.0), uv, color);
}

@fragment
fn fs_overlay(in: OverlayOut) -> @location(0) vec4f {
  return vec4f(in.color.rgb, in.color.a * textureSampleLevel(atlas, atlas_sampler, in.uv, 0.0).r);
}
