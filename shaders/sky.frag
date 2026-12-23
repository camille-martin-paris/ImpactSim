// SPDX-License-Identifier: Apache-2.0
#version 450
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec2 screen;
layout(location = 0) out vec4 outColour;

void main() {
    if (scene.parameters.x > 3.5) {
        vec3 direction = normalize(scene.cameraForward.xyz + (screen.x * 2.0 - 1.0) * scene.cameraRight.xyz + (1.0 - screen.y * 2.0) * scene.cameraUp.xyz);
        // The sun, a small bright disc with a halo.
        float towards = max(dot(direction, normalize(scene.light.xyz)), 0.0);
        vec3 colour = sky(direction) * 1.6 + vec3(1.0, 0.95, 0.85) * (pow(towards, 900.0) * 20.0 + pow(towards, 12.0) * 0.25);
        outColour = vec4(display(colour), 1.0);
        return;
    }
    float t = smoothstep(0.0, 1.0, screen.y);
    vec3 colour = mix(scene.backgroundTop.rgb, scene.backgroundBottom.rgb, t);
    // A faint vignette draws the eye to the centre.
    vec2 d = screen - 0.5;
    colour *= 1.0 - 0.25 * dot(d, d);
    outColour = vec4(colour, 1.0);
}
