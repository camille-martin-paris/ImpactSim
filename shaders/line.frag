// SPDX-License-Identifier: Apache-2.0
#version 450
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec4 lineColour;
layout(location = 0) out vec4 outColour;

void main() {
    // A tint with a negative alpha replaces the colour of the vertices, as for the edges of a mesh.
    outColour = draw.tint.a < 0.0 ? vec4(draw.tint.rgb, -draw.tint.a) : vec4(lineColour.rgb * draw.tint.rgb, draw.tint.a);
}
