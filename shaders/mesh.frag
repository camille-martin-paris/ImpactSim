// SPDX-License-Identifier: Apache-2.0
#version 450
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(set = 0, binding = 1) uniform sampler2DShadow shadowMap;
layout(set = 0, binding = 2) uniform sampler2DArray textures;  // 0: grain; 1: tyre tread; 2: asphalt; 3: honeycomb

layout(location = 0) in vec3 worldPosition;
layout(location = 1) in vec3 worldNormal;
layout(location = 2) in vec3 texturePosition;
layout(location = 3) in float fringe;
layout(location = 4) in vec4 baseColour;
layout(location = 5) flat in int surface;
layout(location = 6) in vec4 shadowPosition;

layout(location = 0) out vec4 outColour;

// A texture projected along the three axes and blended by the normal: no seams, and no texture coordinates to carry.
vec3 triplanar(float layer, vec3 p, vec3 n, float size) {
    vec3 w = pow(abs(n), vec3(4.0));
    w /= w.x + w.y + w.z;
    return texture(textures, vec3(p.yz / size, layer)).rgb * w.x + texture(textures, vec3(p.xz / size, layer)).rgb * w.y +
           texture(textures, vec3(p.xy / size, layer)).rgb * w.z;
}

vec3 colourScale(float t) {
    float bands = scene.parameters.y;
    t = clamp(t, 0.0, 1.0);
    if (bands > 0.5)
        t = min(floor(t * bands), bands - 1.0) / (bands - 1.0);
    float x = t * 15.0;
    int i = int(min(floor(x), 14.0));
    return mix(scene.scale[i].rgb, scene.scale[i + 1].rgb, x - float(i));
}

float shadow() {
    if (scene.light.w < 0.5)
        return 1.0;
    vec3 p = shadowPosition.xyz / shadowPosition.w;
    vec2 uv = p.xy * 0.5 + 0.5;
    if (uv.x < 0.0 || uv.x > 1.0 || uv.y < 0.0 || uv.y > 1.0 || p.z > 1.0)
        return 1.0;
    float lit = 0.0;
    vec2 texel = 1.0 / vec2(textureSize(shadowMap, 0));
    for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
            lit += texture(shadowMap, vec3(uv + vec2(x, y) * texel * 1.5, p.z - 0.0015));
    return lit / 9.0;
}

float gridLine(vec2 p, float spacing) {
    vec2 g = abs(fract(p / spacing - 0.5) - 0.5) / fwidth(p / spacing);
    return 1.0 - min(min(g.x, g.y), 1.0);
}

// Black and yellow quadrants, as on the targets of a crash test.
float target(vec3 p, float size) {
    vec3 q = floor(p / size);
    return mod(q.x + q.y + q.z, 2.0);
}

// The cracks of a crazed pane: 1 on the walls between cells scattered in the glass, 0 inside them.
float cracks(vec3 p, float size) {
    p /= size;
    vec3 cell = floor(p), f = fract(p);
    float nearest = 8.0, second = 8.0;
    for (int x = -1; x <= 1; ++x)
        for (int y = -1; y <= 1; ++y)
            for (int z = -1; z <= 1; ++z) {
                vec3 o = vec3(x, y, z), c = cell + o;
                vec3 h = fract(sin(vec3(dot(c, vec3(127.1, 311.7, 74.7)), dot(c, vec3(269.5, 183.3, 246.1)), dot(c, vec3(113.5, 271.9, 124.6)))) * 43758.5453);
                float d = length(o + h - f);
                if (d < nearest) {
                    second = nearest;
                    nearest = d;
                } else if (d < second)
                    second = d;
            }
    return 1.0 - smoothstep(0.0, 0.07, second - nearest);
}

void main() {
    int mode = int(scene.parameters.x + 0.5);
    vec3 view = normalize(scene.camera.xyz - worldPosition);
    vec3 facet = normalize(cross(dFdx(worldPosition), dFdy(worldPosition)));
    if (dot(facet, view) < 0.0)
        facet = -facet;
    vec3 normal = length(worldNormal) > 0.1 ? normalize(worldNormal) : facet;
    if (dot(normal, view) < 0.0)
        normal = -normal;
    vec3 sun = normalize(scene.light.xyz);
    bool vehicle = surface <= plastic || surface == lamp;
    float opacity = draw.tint.a;
    vec3 colour;

    if (surface == ground && draw.flags.y > 0.5) {
        // A measuring floor: a line every metre, a stronger one every five, fading with distance.
        float fade = exp(-0.012 * dot(worldPosition.xy - scene.camera.xy, worldPosition.xy - scene.camera.xy));
        float lines = max(gridLine(worldPosition.xy, 1.0) * 0.45, gridLine(worldPosition.xy, 5.0) * 0.9);
        outColour = vec4(draw.tint.rgb, lines * fade * opacity);
        return;
    }

    if (mode == modeHiddenLine) {
        vec3 base = vehicle ? vec3(0.95) : surface == skin || surface == joint ? vec3(1.0, 0.86, 0.45) : vec3(0.80, 0.82, 0.85);
        colour = base * (0.72 + 0.28 * dot(facet, view));
    } else if (mode == modeShaded) {
        vec3 base = baseColour.rgb;
        if (surface == skin)
            base = mix(base, vec3(0.08), 0.85 * target(texturePosition, 0.05) * step(0.5, baseColour.a));
        float crack = surface == crazed ? cracks(texturePosition, 0.045) : 0.0;
        if (surface == crazed)
            base = mix(base, vec3(1.0), 0.30 + 0.65 * crack);
        else if (surface == shard)
            base = vec3(0.72, 0.90, 0.88);
        float diffuse = 0.42 + 0.38 * max(dot(facet, sun), 0.0) + 0.20 * dot(facet, view);
        float highlight = pow(max(dot(facet, normalize(sun + view)), 0.0), 40.0) * 0.25;
        colour = base * diffuse + highlight;
        if (surface == glass)
            opacity *= 0.35;
        else if (surface == crazed)
            opacity *= mix(0.60, 0.97, crack);
    } else if (mode == modeFringe) {
        vec3 base = vehicle ? colourScale(fringe) : vec3(0.62, 0.64, 0.68);
        if (surface == skin || surface == joint)
            base = vec3(0.85, 0.72, 0.38);
        colour = base * (0.62 + 0.38 * abs(dot(facet, view)));
    } else if (mode == modeXRay) {
        float rim = 1.0 - abs(dot(normal, view));
        colour = baseColour.rgb * (0.55 + 0.45 * rim);
        if (vehicle)
            opacity *= mix(0.07, 0.65, rim * rim);
    } else {
        // Realistic: sunlight with shadows, the sky as ambient light and in reflections, textures on every material.
        vec3 albedo = pow(baseColour.rgb, vec3(2.2));
        float roughness = 0.5, metallic = 0.0, coat = 0.0;
        float crazing = 0.0;
        vec3 grain = triplanar(0.0, texturePosition, normal, 0.35);
        if (surface == paint) {
            albedo *= 0.92 + 0.16 * grain.g;
            roughness = 0.38; metallic = 0.35; coat = 1.0;
            normal = normalize(normal + (grain - 0.5) * 0.03);
        } else if (surface == metal || surface == steel) {
            albedo *= 0.75 + 0.5 * grain.r;
            roughness = 0.45; metallic = 0.9;
        } else if (surface == glass) {
            albedo = vec3(0.02, 0.03, 0.035);
            roughness = 0.05; coat = 1.0;
        } else if (surface == crazed) {
            // Laminated glass that has cracked: white lines on a pane gone milky.
            crazing = cracks(texturePosition, 0.045);
            albedo = mix(vec3(0.20, 0.27, 0.28), vec3(0.85), crazing);
            roughness = mix(0.25, 0.7, crazing); coat = 0.6;
        } else if (surface == shard) {
            albedo = vec3(0.45, 0.68, 0.66);
            roughness = 0.12; coat = 1.0;
        } else if (surface == rubber) {
            albedo = vec3(0.018) * (0.5 + triplanar(1.0, texturePosition, normal, 0.22).r);
            roughness = 0.9;
        } else if (surface == plastic) {
            albedo *= 0.8 + 0.4 * grain.b;
            roughness = 0.7;
        } else if (surface == ground) {
            vec3 asphalt = texture(textures, vec3(worldPosition.xy / 1.7, 2.0)).rgb;
            albedo = vec3(0.045, 0.047, 0.05) * (0.55 + 0.9 * asphalt.r);
            // Lane markings along the direction of travel.
            float lane = step(abs(abs(worldPosition.y) - 1.75), 0.06) * step(fract(worldPosition.x / 6.0), 0.5);
            albedo = mix(albedo, vec3(0.75), lane * (0.6 + 0.4 * asphalt.g));
            roughness = 0.95;
        } else if (surface == concrete) {
            albedo = vec3(0.42, 0.41, 0.39) * (0.6 + 0.8 * triplanar(2.0, texturePosition, normal, 1.3).g);
            roughness = 0.9;
        } else if (surface == honeycomb) {
            vec3 cells = triplanar(3.0, texturePosition, normal, 0.12);
            albedo = vec3(0.62, 0.63, 0.65) * (0.25 + 0.75 * cells.r);
            roughness = 0.4; metallic = 0.8;
        } else if (surface == skin) {
            albedo = mix(albedo, vec3(0.01), 0.9 * target(texturePosition, 0.05) * step(0.5, baseColour.a));
            roughness = 0.55;
        } else if (surface == belt) {
            albedo *= 0.6 + 0.6 * grain.r;
            roughness = 0.9;
        } else if (surface == fabric) {
            albedo = vec3(0.82, 0.82, 0.80) * (0.85 + 0.3 * grain.g);
            roughness = 0.85;
        }
        float lit = shadow();
        float nl = max(dot(normal, sun), 0.0);
        vec3 halfway = normalize(sun + view);
        float nv = max(dot(normal, view), 0.0);
        float shininess = 2.0 / pow(roughness, 4.0) - 2.0;
        float specular = pow(max(dot(normal, halfway), 0.0), shininess) * (shininess + 8.0) / 25.0;
        float fresnel = pow(1.0 - nv, 5.0);
        vec3 f0 = mix(vec3(0.04), albedo, metallic);
        vec3 reflection = sky(reflect(-view, normal));
        vec3 sunlight = vec3(3.1, 2.95, 2.7) * nl * lit;
        vec3 ambient = sky(normal) * 0.42 + vec3(0.04);
        colour = albedo * (1.0 - metallic) * (sunlight + ambient);
        colour += (f0 + (1.0 - f0) * fresnel) * (sunlight * specular + reflection * (1.0 - roughness) * (0.35 + 0.65 * metallic));
        // The clear coat of paint and the surface of glass mirror the sky.
        colour += coat * (0.04 + 0.96 * fresnel) * (reflection * 0.55 + vec3(3.0) * pow(max(dot(normal, halfway), 0.0), 600.0) * lit);
        if (surface == lamp)
            colour = pow(baseColour.rgb, vec3(2.2)) * 1.6;
        if (surface == glass)
            opacity *= mix(0.30, 0.9, fresnel);
        else if (surface == crazed)
            opacity *= mix(0.62, 0.97, max(crazing, fresnel));
        // Distance haze, exposure and the display curve.
        float distance = length(scene.camera.xyz - worldPosition);
        colour = mix(colour, sky(vec3(-view.xy, 0.0)) * 1.6, 1.0 - exp(-max(distance - 12.0, 0.0) * 0.006));
        colour = display(colour);
    }
    outColour = vec4(colour * draw.tint.rgb, opacity);
}
