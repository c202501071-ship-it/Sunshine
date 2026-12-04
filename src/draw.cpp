#include "draw.h"

#include <glad/glad.h>

#include <array>
#include <cctype>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr const char* kVertexShaderSource = R"(#version 330 core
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
)";

constexpr const char* kFragmentShaderSource = R"(#version 330 core
out vec4 FragColor;
uniform vec3 uColor;
void main() { FragColor = vec4(uColor, 1.0); }
)";

struct BoxRenderer {
    GLuint program = 0;
    GLuint vao = 0;
    GLuint vbo = 0;
    GLuint textVao = 0;
    GLuint textVbo = 0;
    GLint centerLoc = -1;
    GLint sizeLoc = -1;
    GLint angleLoc = -1;
    GLint colorLoc = -1;
};

BoxRenderer gRenderer;

std::array<unsigned char, 7> glyphFor(char character) {
    using Glyph = std::array<unsigned char, 7>;
    switch (std::toupper(static_cast<unsigned char>(character))) {
        case 'A': return Glyph{0x0E, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11};
        case 'B': return Glyph{0x1E, 0x11, 0x11, 0x1E, 0x11, 0x11, 0x1E};
        case 'C': return Glyph{0x0F, 0x10, 0x10, 0x10, 0x10, 0x10, 0x0F};
        case 'D': return Glyph{0x1E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1E};
        case 'E': return Glyph{0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x1F};
        case 'F': return Glyph{0x1F, 0x10, 0x10, 0x1E, 0x10, 0x10, 0x10};
        case 'G': return Glyph{0x0F, 0x10, 0x10, 0x17, 0x11, 0x11, 0x0F};
        case 'H': return Glyph{0x11, 0x11, 0x11, 0x1F, 0x11, 0x11, 0x11};
        case 'I': return Glyph{0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x1F};
        case 'J': return Glyph{0x07, 0x02, 0x02, 0x02, 0x12, 0x12, 0x0C};
        case 'K': return Glyph{0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11};
        case 'L': return Glyph{0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1F};
        case 'M': return Glyph{0x11, 0x1B, 0x15, 0x15, 0x11, 0x11, 0x11};
        case 'N': return Glyph{0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11};
        case 'O': return Glyph{0x0E, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
        case 'P': return Glyph{0x1E, 0x11, 0x11, 0x1E, 0x10, 0x10, 0x10};
        case 'Q': return Glyph{0x0E, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0D};
        case 'R': return Glyph{0x1E, 0x11, 0x11, 0x1E, 0x14, 0x12, 0x11};
        case 'S': return Glyph{0x0F, 0x10, 0x10, 0x0E, 0x01, 0x01, 0x1E};
        case 'T': return Glyph{0x1F, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04};
        case 'U': return Glyph{0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0E};
        case 'V': return Glyph{0x11, 0x11, 0x11, 0x11, 0x11, 0x0A, 0x04};
        case 'W': return Glyph{0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0A};
        case 'X': return Glyph{0x11, 0x11, 0x0A, 0x04, 0x0A, 0x11, 0x11};
        case 'Y': return Glyph{0x11, 0x11, 0x0A, 0x04, 0x04, 0x04, 0x04};
        case 'Z': return Glyph{0x1F, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1F};
        case '0': return Glyph{0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E};
        case '1': return Glyph{0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E};
        case '2': return Glyph{0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F};
        case '3': return Glyph{0x1E, 0x01, 0x01, 0x0E, 0x01, 0x01, 0x1E};
        case '4': return Glyph{0x02, 0x06, 0x0A, 0x12, 0x1F, 0x02, 0x02};
        case '5': return Glyph{0x1F, 0x10, 0x10, 0x1E, 0x01, 0x01, 0x1E};
        case '6': return Glyph{0x0E, 0x10, 0x10, 0x1E, 0x11, 0x11, 0x0E};
        case '7': return Glyph{0x1F, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08};
        case '8': return Glyph{0x0E, 0x11, 0x11, 0x0E, 0x11, 0x11, 0x0E};
        case '9': return Glyph{0x0E, 0x11, 0x11, 0x0F, 0x01, 0x01, 0x0E};
        case ':': return Glyph{0x00, 0x04, 0x04, 0x00, 0x04, 0x04, 0x00};
        case '.': return Glyph{0x00, 0x00, 0x00, 0x00, 0x00, 0x0C, 0x0C};
        case '/': return Glyph{0x01, 0x01, 0x02, 0x04, 0x08, 0x10, 0x10};
        case '%': return Glyph{0x11, 0x12, 0x02, 0x04, 0x08, 0x09, 0x11};
        case '-': return Glyph{0x00, 0x00, 0x00, 0x1F, 0x00, 0x00, 0x00};
        case '|': return Glyph{0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04};
        case '!': return Glyph{0x04, 0x04, 0x04, 0x04, 0x04, 0x00, 0x04};
        case '?': return Glyph{0x0E, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04};
        case ' ': return Glyph{};
        default: return Glyph{0x1F, 0x11, 0x01, 0x02, 0x04, 0x00, 0x04};
    }
}

GLuint compileShader(GLenum type, const char* source) {
    GLuint shader = glCreateShader(type);
    glShaderSource(shader, 1, &source, nullptr);
    glCompileShader(shader);

    GLint compiled = 0;
    glGetShaderiv(shader, GL_COMPILE_STATUS, &compiled);
    if (!compiled) {
        char log[512];
        glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
        glDeleteShader(shader);
        throw std::runtime_error(std::string("Shader compilation failed: ") + log);
    }
    return shader;
}

GLuint createProgram(const char* vertexSource, const char* fragmentSource) {
    GLuint vertexShader = compileShader(GL_VERTEX_SHADER, vertexSource);
    GLuint fragmentShader = compileShader(GL_FRAGMENT_SHADER, fragmentSource);

    GLuint program = glCreateProgram();
    glAttachShader(program, vertexShader);
    glAttachShader(program, fragmentShader);
    glLinkProgram(program);
    glDeleteShader(vertexShader);
    glDeleteShader(fragmentShader);

    GLint linked = 0;
    glGetProgramiv(program, GL_LINK_STATUS, &linked);
    if (!linked) {
        char log[512];
        glGetProgramInfoLog(program, sizeof(log), nullptr, log);
        glDeleteProgram(program);
        throw std::runtime_error(std::string("Program linking failed: ") + log);
    }
    return program;
}

}  // namespace

namespace gfx {

void initDraw(int screenWidth, int screenHeight) {
    gRenderer.program = createProgram(kVertexShaderSource, kFragmentShaderSource);
    gRenderer.centerLoc = glGetUniformLocation(gRenderer.program, "uCenter");
    gRenderer.sizeLoc = glGetUniformLocation(gRenderer.program, "uSize");
    gRenderer.angleLoc = glGetUniformLocation(gRenderer.program, "uAngle");
    gRenderer.colorLoc = glGetUniformLocation(gRenderer.program, "uColor");

    glUseProgram(gRenderer.program);
    glUniform2f(glGetUniformLocation(gRenderer.program, "uScreen"),
                static_cast<float>(screenWidth), static_cast<float>(screenHeight));

    constexpr float vertices[] = {
        -0.5f, -0.5f,
         0.5f, -0.5f,
        -0.5f,  0.5f,
         0.5f,  0.5f,
    };

    glGenVertexArrays(1, &gRenderer.vao);
    glGenBuffers(1, &gRenderer.vbo);

    glBindVertexArray(gRenderer.vao);
    glBindBuffer(GL_ARRAY_BUFFER, gRenderer.vbo);
    glBufferData(GL_ARRAY_BUFFER, sizeof(vertices), vertices, GL_STATIC_DRAW);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);
    glEnableVertexAttribArray(0);

    glGenVertexArrays(1, &gRenderer.textVao);
    glGenBuffers(1, &gRenderer.textVbo);
    glBindVertexArray(gRenderer.textVao);
    glBindBuffer(GL_ARRAY_BUFFER, gRenderer.textVbo);
    glBufferData(GL_ARRAY_BUFFER, 0, nullptr, GL_DYNAMIC_DRAW);
    glVertexAttribPointer(0, 2, GL_FLOAT, GL_FALSE, 2 * sizeof(float), nullptr);
    glEnableVertexAttribArray(0);

    glBindBuffer(GL_ARRAY_BUFFER, 0);
    glBindVertexArray(0);
}

void shutdownDraw() {
    glDeleteVertexArrays(1, &gRenderer.vao);
    glDeleteBuffers(1, &gRenderer.vbo);
    glDeleteVertexArrays(1, &gRenderer.textVao);
    glDeleteBuffers(1, &gRenderer.textVbo);
    glDeleteProgram(gRenderer.program);
    gRenderer = BoxRenderer{};
}

void clear(float red, float green, float blue) {
    glClearColor(red, green, blue, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
}

void drawBox(float x, float y, float width, float height, float angleRadians, float r, float g,
             float b) {
    glUseProgram(gRenderer.program);
    glUniform2f(gRenderer.centerLoc, x, y);
    glUniform2f(gRenderer.sizeLoc, width, height);
    glUniform1f(gRenderer.angleLoc, angleRadians);
    glUniform3f(gRenderer.colorLoc, r, g, b);
    glBindVertexArray(gRenderer.vao);
    glDrawArrays(GL_TRIANGLE_STRIP, 0, 4);
}

void drawText(const std::string& text, float x, float y, float pixelSize, float r, float g,
              float b) {
    std::vector<float> vertices;
    vertices.reserve(text.size() * 5 * 7 * 12);
    float cursorX = x;
    float cursorY = y;
    for (char character : text) {
        if (character == '\n') {
            cursorX = x;
            cursorY += pixelSize * 9.0f;
            continue;
        }

        const auto glyph = glyphFor(character);
        for (int row = 0; row < 7; ++row) {
            for (int column = 0; column < 5; ++column) {
                if ((glyph[row] & (1 << (4 - column))) == 0) {
                    continue;
                }

                const float left = cursorX + column * pixelSize;
                const float top = cursorY + row * pixelSize;
                const float right = left + pixelSize;
                const float bottom = top + pixelSize;
                vertices.insert(vertices.end(), {
                        left, top, right, top, left, bottom,
                        left, bottom, right, top, right, bottom,
                });
            }
        }
        cursorX += pixelSize * 6.0f;
    }
    if (vertices.empty()) {
        return;
    }

    // Batch the bitmap glyph pixels into one draw call for each text block.
    glUseProgram(gRenderer.program);
    glUniform2f(gRenderer.centerLoc, 0.0f, 0.0f);
    glUniform2f(gRenderer.sizeLoc, 1.0f, 1.0f);
    glUniform1f(gRenderer.angleLoc, 0.0f);
    glUniform3f(gRenderer.colorLoc, r, g, b);
    glBindVertexArray(gRenderer.textVao);
    glBindBuffer(GL_ARRAY_BUFFER, gRenderer.textVbo);
    glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(float), vertices.data(),
                 GL_DYNAMIC_DRAW);
    glDrawArrays(GL_TRIANGLES, 0, static_cast<GLsizei>(vertices.size() / 2));
}

}  // namespace gfx
