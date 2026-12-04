#include "core/scene_manager.h"

#include <stdexcept>
#include <utility>

namespace gfx {

SceneManager::~SceneManager() {
    if (activeScene_) {
        activeScene_->onExit();
    }
}

void SceneManager::setInitialScene(std::unique_ptr<Scene> scene) {
    if (activeScene_ || !scene) {
        throw std::logic_error("An initial scene can only be set once and must not be null");
    }
    activeScene_ = std::move(scene);
    activeScene_->onEnter();
}

void SceneManager::requestSceneChange(std::unique_ptr<Scene> scene) {
    if (!scene) {
        throw std::invalid_argument("A scene change requires a valid scene");
    }
    requestedScene_ = std::move(scene);
}

void SceneManager::update(float deltaTime) {
    if (activeScene_) {
        activeScene_->update(deltaTime);
    }
    // Swap only after the callback returns, so a scene cannot destroy itself mid-update.
    applyRequestedChange();
}

void SceneManager::render() {
    if (activeScene_) {
        activeScene_->render();
    }
}

void SceneManager::applyRequestedChange() {
    if (!requestedScene_) {
        return;
    }
    if (activeScene_) {
        activeScene_->onExit();
    }
    activeScene_ = std::move(requestedScene_);
    activeScene_->onEnter();
}

}  // namespace gfx