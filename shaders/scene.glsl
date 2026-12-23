// SPDX-License-Identifier: Apache-2.0
// What every shader knows about the scene.
layout(set = 0, binding = 0) uniform Scene {
    mat4 viewProjection;
    mat4 lightViewProjection;
    vec4 camera;       // xyz: position of the eye
    vec4 light;        // xyz: direction towards the sun; w: 1 with shadows
    vec4 parameters;   // x: surface mode; y: bands of the colour scale (0: continuous); z: exposure
    vec4 backgroundTop;
    vec4 backgroundBottom;
    vec4 scale[16];    // colour scale of the fringe plots
    vec4 cameraRight;  // the axes of the camera, scaled to the edges of the image
    vec4 cameraUp;
    vec4 cameraForward;
} scene;

layout(push_constant) uniform Draw {
    vec4 tint;   // multiplies the colour; a: opacity
    vec4 flags;  // x: depth offset of lines; y: 1 to draw the ground as a grid
} draw;

const int modeHiddenLine = 0, modeShaded = 1, modeFringe = 2, modeXRay = 3, modeRealistic = 4;
const int paint = 0, metal = 1, glass = 2, rubber = 3, plastic = 4, ground = 5, concrete = 6, honeycomb = 7, skin = 8, joint = 9, belt = 10,
          fabric = 11, steel = 12, lamp = 13, crazed = 14, shard = 15;

// The sky of the realistic view: a clear day, brighter at the horizon.
vec3 sky(vec3 direction) {
    float up = clamp(direction.z, -1.0, 1.0);
    vec3 horizon = vec3(0.78, 0.84, 0.92), zenith = vec3(0.22, 0.42, 0.78), below = vec3(0.20, 0.20, 0.21);
    return up > 0.0 ? mix(horizon, zenith, pow(up, 0.55)) : mix(horizon, below, pow(-up, 0.4));
}

// From light to the screen: exposure, a soft shoulder and the display curve.
vec3 display(vec3 colour) {
    colour *= scene.parameters.z;
    colour = colour / (1.0 + colour);
    return pow(colour, vec3(1.0 / 2.2));
}
