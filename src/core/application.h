#pragma once

#include <functional>

#include "core/glfw_context.h"
#include "core/window.h"

namespace gfx {

class Application {
public:
    using FrameCallback = std::function<void(Window&, float)>;

    explicit Application(const WindowConfig& config);
    ~Application();

    Application(const Application&) = delete;
    Application& operator=(const Application&) = delete;

    Window& window();
    void run(const FrameCallback& frame);

private:
    GlfwContext context_;
    Window window_;
    bool drawingInitialized_ = false;
};

}  // namespace gfx