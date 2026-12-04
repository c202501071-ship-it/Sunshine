#include "game/title_scene.h"

#include <utility>

#include "render/garden_renderer.h"

namespace game {

TitleScene::TitleScene(gfx::Window& window, gfx::AudioManager& audio,
                       const std::vector<LevelDefinition>& levels,
                       std::size_t selectedLevel, StartGame startGame)
    : window_(window), audio_(audio), levels_(levels), selectedLevel_(selectedLevel),
      startGame_(std::move(startGame)) {}

void TitleScene::update(float) {
    const bool mouseDown = window_.isMouseButtonPressed(gfx::MouseButton::Left);
    const bool previousKeyDown = window_.isKeyPressed(gfx::Key::Left);
    const bool nextKeyDown = window_.isKeyPressed(gfx::Key::Right);
    const bool startKeyDown = window_.isKeyPressed(gfx::Key::Enter) ||
                              window_.isKeyPressed(gfx::Key::KeypadEnter);

    double cursorX = 0.0;
    double cursorY = 0.0;
    window_.getCursorPosition(cursorX, cursorY);
    const bool clickStarted = mouseDown && !mouseWasDown_;
    const bool clickedPrevious = clickStarted && cursorX >= 80.0 && cursorX <= 190.0 &&
                                 cursorY >= 207.0 && cursorY <= 253.0;
    const bool clickedNext = clickStarted && cursorX >= 610.0 && cursorX <= 720.0 &&
                             cursorY >= 207.0 && cursorY <= 253.0;
    const bool clickedStart = clickStarted && cursorX >= 250.0 && cursorX <= 550.0 &&
                              cursorY >= 493.0 && cursorY <= 537.0;

    // Keep title navigation local to the title scene; level physics is built on start.
    if ((previousKeyDown && !previousKeyWasDown_) || clickedPrevious) {
        selectedLevel_ = (selectedLevel_ + levels_.size() - 1) % levels_.size();
        audio_.play(gfx::SoundCue::UiButton);
    } else if ((nextKeyDown && !nextKeyWasDown_) || clickedNext) {
        selectedLevel_ = (selectedLevel_ + 1) % levels_.size();
        audio_.play(gfx::SoundCue::UiButton);
    }

    const bool startRequested = (startKeyDown && !startKeyWasDown_) || clickedStart;
    previousKeyWasDown_ = previousKeyDown;
    nextKeyWasDown_ = nextKeyDown;
    startKeyWasDown_ = startKeyDown;
    mouseWasDown_ = mouseDown;
    if (startRequested) {
        audio_.play(gfx::SoundCue::UiButton);
        startGame_(selectedLevel_);
    }
}

void TitleScene::render() {
    const LevelDefinition& selectedLevel = levels_[selectedLevel_];
    render::drawTitleScreen(selectedLevel.groundTop, selectedLevel.name, selectedLevel_,
                            levels_.size());
}

}  // namespace game