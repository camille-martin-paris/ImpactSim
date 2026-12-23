// SPDX-License-Identifier: Apache-2.0
#version 450
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec3 position;
layout(location = 4) in vec4 colour;

layout(location = 0) out vec4 lineColour;

void main() {
    lineColour = colour;
    gl_Position = scene.viewProjection * vec4(position, 1.0);
    // Lines stand a little in front of the surface they outline.
    gl_Position.z -= draw.flags.x * gl_Position.w;
}
