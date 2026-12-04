#pragma once

#include <memory>

#include "core/scene.h"

namespace gfx {

class SceneManager {
public:
    ~SceneManager();

    SceneManager() = default;
    SceneManager(const SceneManager&) = delete;
    SceneManager& operator=(const SceneManager&) = delete;

    void setInitialScene(std::unique_ptr<Scene> scene);
    void requestSceneChange(std::unique_ptr<Scene> scene);
    void update(float deltaTime);
    void render();

private:
    void applyRequestedChange();

    std::unique_ptr<Scene> activeScene_;
    std::unique_ptr<Scene> requestedScene_;
};

}  // namespace gfx