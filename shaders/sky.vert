// SPDX-License-Identifier: Apache-2.0
#version 450

layout(location = 0) out vec2 screen;

void main() {
    // One triangle that covers the screen.
    screen = vec2((gl_VertexIndex << 1) & 2, gl_VertexIndex & 2);
    gl_Position = vec4(screen * 2.0 - 1.0, 1.0, 1.0);
}
