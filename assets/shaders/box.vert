#version 330 core
layout (location = 0) in vec2 aPos;
uniform vec2 uScreen;
uniform vec2 uCenter;
uniform vec2 uSize;
uniform float uAngle;
void main() {
    vec2 local = aPos * uSize;
    float c = cos(uAngle);
    float s = sin(uAngle);
    vec2 pixel = uCenter + vec2(c * local.x - s * local.y, s * local.x + c * local.y);
    gl_Position = vec4(pixel.x / uScreen.x * 2.0 - 1.0, 1.0 - pixel.y / uScreen.y * 2.0, 0.0, 1.0);
}