// SPDX-License-Identifier: Apache-2.0
#version 450
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in vec3 reference;  // where the point was before the impact: textures hold on to the sheet metal
layout(location = 3) in float scalar;    // value of the fringe plot, 0 to 1
layout(location = 4) in vec4 colour;
layout(location = 5) in float material;

layout(location = 0) out vec3 worldPosition;
layout(location = 1) out vec3 worldNormal;
layout(location = 2) out vec3 texturePosition;
layout(location = 3) out float fringe;
layout(location = 4) out vec4 baseColour;
layout(location = 5) flat out int surface;
layout(location = 6) out vec4 shadowPosition;

void main() {
    worldPosition = position;
    worldNormal = normal;
    texturePosition = reference;
    fringe = scalar;
    baseColour = colour;
    surface = int(material + 0.5);
    shadowPosition = scene.lightViewProjection * vec4(position, 1.0);
    gl_Position = scene.viewProjection * vec4(position, 1.0);
}
