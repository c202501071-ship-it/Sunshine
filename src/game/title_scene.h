#pragma once

#include <cstddef>
#include <functional>
#include <vector>

#include "core/audio_manager.h"
#include "core/scene.h"
#include "core/window.h"
#include "game/level.h"

namespace game {

class TitleScene final : public gfx::Scene {
public:
    using StartGame = std::function<void(std::size_t)>;

    TitleScene(gfx::Window& window, gfx::AudioManager& audio,
               const std::vector<LevelDefinition>& levels,
               std::size_t selectedLevel, StartGame startGame);

    void update(float deltaTime) override;
    void render() override;

private:
    gfx::Window& window_;
    gfx::AudioManager& audio_;
    const std::vector<LevelDefinition>& levels_;
    std::size_t selectedLevel_;
    StartGame startGame_;
    bool mouseWasDown_ = false;
    bool previousKeyWasDown_ = false;
    bool nextKeyWasDown_ = false;
    bool startKeyWasDown_ = false;
};

}  // namespace game