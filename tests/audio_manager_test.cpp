#include "core/audio_manager.h"

int main() {
    gfx::AudioManager audio;
    audio.play(gfx::SoundCue::BugRemoved);
    audio.play(gfx::SoundCue::PlantDamaged);
    audio.play(gfx::SoundCue::LensPlaced);
    audio.play(gfx::SoundCue::LensRemoved);
    audio.play(gfx::SoundCue::LensRotated);
    audio.play(gfx::SoundCue::PlantCured);
    audio.play(gfx::SoundCue::PlantFullyGrown);
    audio.setLoop(gfx::SoundCue::PlantGrowing, true);
    audio.setLoop(gfx::SoundCue::WeedGrowing, true);
    audio.setLoop(gfx::SoundCue::PlantCuring, true);
    audio.stopLoops();
}