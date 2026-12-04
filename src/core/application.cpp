#include "core/application.h"

#include <GLFW/glfw3.h>

#include <algorithm>

#include "core/input.h"
#include "draw.h"

namespace gfx {

Application::Application(const WindowConfig& config) : window_(config) {
    initDraw(config.width, config.height);
    drawingInitialized_ = true;
}

Application::~Application() {
    if (drawingInitialized_) {
        shutdownDraw();
    }
}

Window& Application::window() {
    return window_;
}

AudioManager& Application::audio() {
    return audio_;
}

void Application::run(const FrameCallback& frame) {
    double previousTime = glfwGetTime();
    while (!window_.shouldClose()) {
        processInput(window_);

        const double currentTime = glfwGetTime();
        const float deltaTime = std::min(static_cast<float>(currentTime - previousTime), 0.05f);
        previousTime = currentTime;

        frame(window_, deltaTime);
        window_.swapBuffers();
        window_.pollEvents();
    }
}

}  // namespace gfx