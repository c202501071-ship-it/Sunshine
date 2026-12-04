#pragma once

#include <cstddef>
#include <memory>

namespace gfx {

enum class SoundCue : std::size_t {
    BugRemoved,
    PlantDamaged,
    LensPlaced,
    LensRemoved,
    LensRotated,
    PlantGrowing,
    WeedGrowing,
    PlantCuring,
    PlantCured,
    PlantFullyGrown,
    UiButton,
    GameWon,
    GameLost,
    Count,
};

// Owns optional audio playback and keeps device failures from affecting the game.
class AudioManager {
public:
    AudioManager();
    ~AudioManager();

    AudioManager(const AudioManager&) = delete;
    AudioManager& operator=(const AudioManager&) = delete;

    bool available() const;
    void play(SoundCue cue);
    void setLoop(SoundCue cue, bool enabled);
    void stopLoops();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace gfx