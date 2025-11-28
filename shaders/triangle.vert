#version 330 core
layout (location = 0) in vec2 triVertPos;

// from universe dimensions (2 / screen size)
uniform vec2 scale;

// changes dynamically, from triangle_renderer
// uniform mat2 rot;
uniform vec2 size;
uniform vec2 pos;
uniform vec2 dir;

void main() {
    mat2 rot = mat2(dir.x, dir.y, -dir.y, dir.x);
    gl_Position = vec4(1.0f - scale * (rot * (triVertPos * size) + pos), 0.0, 1.0);
}