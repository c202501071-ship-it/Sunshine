#pragma once

#include <memory>
#include <string>

struct GLFWwindow;

namespace gfx {

struct WindowConfig {
    int width = 800;
    int height = 600;
    std::string title = "OpenGL";
    bool resizable = true;
    int glMajor = 3;
    int glMinor = 3;
};

enum class Key {
    A,
    D,
    Escape,
    Enter,
    KeypadEnter,
    Left,
    Right,
    N,
    R,
    Space,
};

enum class MouseButton {
    Left,
};

class Window {
public:
    explicit Window(const WindowConfig& config);

    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    bool shouldClose() const;
    void close();
    void swapBuffers();
    void pollEvents();
    bool isKeyPressed(Key key) const;
    bool isMouseButtonPressed(MouseButton button) const;
    void getCursorPosition(double& x, double& y) const;
    void setTitle(const std::string& title) const;

private:
    struct Deleter {
        void operator()(GLFWwindow* window) const;
    };

    std::unique_ptr<GLFWwindow, Deleter> handle_;
};

}  // namespace gfx
