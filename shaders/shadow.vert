// SPDX-License-Identifier: Apache-2.0
#version 450
#extension GL_GOOGLE_include_directive : require
#include "scene.glsl"

layout(location = 0) in vec3 position;

void main() {
    gl_Position = scene.lightViewProjection * vec4(position, 1.0);
}
